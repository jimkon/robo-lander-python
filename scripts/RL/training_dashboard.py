"""Browse DQN training runs and replay their recorded episodes."""

import csv
import json
from pathlib import Path

import plotly.graph_objects as go
from shiny import App, reactive, render, req, run_app, ui
from shinywidgets import output_widget, render_plotly

from robo_lander.settings import LanderSettings, SimulatorSettings
from robo_lander.simulation.replay import render_replay_html
from robo_lander.solutions.dqn import EmptyMapPointEnv, TRANSITION_COLUMNS


RUN_ROOT = Path(__file__).resolve().parents[2] / "tmp" / "RL" / "train"


def read_episodes(dataset):
    """Read completed episodes in collection order without retaining every observation."""
    episodes = {}
    total = 0.0
    with dataset.open(newline="", encoding="utf-8") as stream:
        rows = csv.DictReader(stream)
        if not set(TRANSITION_COLUMNS).issubset(rows.fieldnames or ()):
            raise ValueError("The CSV is missing required transition columns.")
        for row in rows:
            if row["step"] == "0":
                total = 0.0
            total += float(row["reward"])
            if row["is_done"] == "1":
                episodes[row["episode"]] = (total, int(row["step"]) + 1, json.loads(row["next_state"])[9] >= 1)
    return episodes


def read_episode(dataset, episode):
    """Reconstruct the recorded flight from the observation vectors in the CSV."""
    settings = LanderSettings.from_toml()
    fuel_scale = max(1.0, SimulatorSettings.from_toml().initial_fuel)
    scale = EmptyMapPointEnv.POSITION_SCALE
    dt = EmptyMapPointEnv.STEP_SECONDS
    limit = EmptyMapPointEnv.ARENA_LIMIT

    def flight_state(observation):
        dx, dy, vx, vy, angle, throttle, fuel, goal_x, goal_y, _ = observation
        return {"position": [(dx + goal_x) * scale, (dy + goal_y) * scale],
                "velocity": [vx * scale, vy * scale],
                "angle": settings.upright_angle + angle * max(1.0, settings.max_abs_angle),
                "throttle": throttle * max(1.0, settings.max_throttle), "fuel": fuel * fuel_scale}

    records = []
    with dataset.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row["episode"] != episode:
                continue
            if not records:
                initial = json.loads(row["state"])
                target = [initial[7] * scale, initial[8] * scale]
                records.append({"step": 0, "time": 0, "state": flight_state(initial)})
            observation = json.loads(row["next_state"])
            state = flight_state(observation)
            step = int(row["step"]) + 1
            records.append({"step": step, "time": step * dt, "state": state, "reward": float(row["reward"])})
            if row["is_done"] == "1":
                event = "Target held" if observation[9] >= 1 else "Episode ended"
                if max(map(abs, state["position"])) > limit + 1e-4:
                    event = "Out of bounds"
                records[-1]["events"] = [event]
                return records, {"lines": [], "target": target, "targetRadius": 5, "arenaLimit": limit}
    raise ValueError("This episode has no recorded ending.")


def plot_episode(records, template):
    steps = [record["step"] for record in records]
    figure = go.Figure()
    for field, label, axis, colors in (
        ("position", "Position", "y", ("#56b4e9", "#0072b2")),
        ("velocity", "Velocity", "y2", ("#e69f00", "#d55e00")),
    ):
        for component, coordinate in enumerate("XY"):
            figure.add_scatter(x=steps, y=[record["state"][field][component] for record in records],
                               name=f"{label} {coordinate}", mode="lines", yaxis=axis,
                               line=dict(color=colors[component], dash="solid" if component == 0 else "dash"),
                               hovertemplate="%{y:.2f}")
    figure.add_scatter(x=steps, y=[record.get("reward") for record in records], name="Reward",
                       mode="lines", yaxis="y3", line=dict(color="#cc79a7"), hovertemplate="%{y:.2f}")
    figure.update_layout(
        template=template, hovermode="x unified",
        xaxis=dict(title="Step", domain=[0, 0.87]),
        yaxis=dict(title="Position (map units)"),
        yaxis2=dict(title="Velocity (map units/s)", overlaying="y", side="right", showgrid=False),
        yaxis3=dict(title="Reward", overlaying="y", side="right", anchor="free", position=1, showgrid=False),
        legend=dict(orientation="h", y=1.02, yanchor="bottom"),
        margin=dict(l=65, r=65, t=60, b=55),
    )
    return figure


app_ui = ui.page_fluid(
    ui.div(ui.h2("DQN training dashboard"), ui.input_dark_mode(id="theme_mode", mode="dark"),
           class_="d-flex justify-content-between align-items-center"),
    ui.layout_columns(ui.input_select("run", "Training run", {}),
                      ui.input_action_button("refresh", "Refresh runs"), col_widths=(8, 4)),
    ui.output_text("status"),
    ui.navset_tab(
        ui.nav_panel("Overview", output_widget("rewards", height="340px"),
                     output_widget("lengths", height="240px")),
        ui.nav_panel("Episode replay", ui.output_ui("episode_selector"), ui.output_ui("replay"),
                     output_widget("episode_chart", height="380px")),
    ),
    title="DQN training dashboard",
)


def server(input, output, session):
    @reactive.calc
    def plot_template():
        return "plotly_white" if input.theme_mode() == "light" else "plotly_dark"

    @reactive.calc
    def runs():
        input.refresh()
        return {path.parent.name: path for path in sorted(RUN_ROOT.glob("*/transitions.csv"), reverse=True)}

    @reactive.effect
    def update_runs():
        available = runs()
        with reactive.isolate():
            selected = input.run()
        ui.update_select("run", choices=list(available), selected=selected if selected in available else next(iter(available), ""))

    @reactive.calc
    def dataset():
        return runs().get(input.run())

    @reactive.calc
    def summary():
        try:
            return (read_episodes(dataset()), "") if dataset() else ({}, "")
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            return {}, f"Could not read this dataset: {error}"

    @render.text
    def status():
        episodes, error = summary()
        if error:
            return error
        if not runs():
            return "No runs with a transitions.csv file found in tmp/RL/train."
        if not episodes:
            return "No completed episodes in this run."
        successes = sum(success for _, _, success in episodes.values())
        return f"{len(episodes):,} completed episodes · {successes:,} held the target at the end"

    def plot_history(column, label, *, mark_success=False):
        episodes, _ = summary()
        req(episodes)
        values = list(episodes.values())
        numbers = list(range(1, len(values) + 1))
        figure = go.Figure(go.Scatter(x=numbers, y=[row[column] for row in values], mode="lines",
                                      line=dict(color="#246ba0", width=1), showlegend=False,
                                      hovertemplate=f"Episode %{{x}}<br>{label} %{{y:.2f}}<extra></extra>"))
        if mark_success:
            successes = [(number, row[0]) for number, row in zip(numbers, values) if row[2]]
            if successes:
                x, y = zip(*successes)
                figure.add_scatter(x=x, y=y, mode="markers", marker=dict(color="#138253"), name="Target held")
        figure.update_layout(template=plot_template(), xaxis_title="Episode", yaxis_title=label,
                             margin=dict(l=60, r=20, t=20, b=50))
        return figure

    @render_plotly
    def rewards():
        return plot_history(0, "Total reward", mark_success=True)

    @render_plotly
    def lengths():
        return plot_history(1, "Steps per episode")

    @render.ui
    def episode_selector():
        episodes, _ = summary()
        if episodes:
            return ui.input_select("episode", "Episode", {
                key: f"{index} · reward {reward:.2f}" + (" · target held" if success else "")
                for index, (key, (reward, _, success)) in enumerate(episodes.items(), start=1)
            })

    @reactive.calc
    def selected_episode():
        episodes, _ = summary()
        req(episodes)
        selected = input.episode()
        req(selected in episodes)
        try:
            return read_episode(dataset(), selected), None
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            return None, error

    @render.ui
    def replay():
        episode, error = selected_episode()
        if error is not None:
            return ui.p(f"Could not read this episode: {error}")
        html = render_replay_html(*episode)
        return ui.tags.iframe(srcdoc=html, sandbox="allow-scripts", title="Episode replay",
                              style="width: 100%; height: 750px; border: 0")

    @render_plotly
    def episode_chart():
        episode, _ = selected_episode()
        req(episode)
        records, _ = episode
        return plot_episode(records, plot_template())


app = App(app_ui, server)


if __name__ == "__main__":
    run_app(app, launch_browser=True)
