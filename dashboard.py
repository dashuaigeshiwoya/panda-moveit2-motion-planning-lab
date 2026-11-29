
# dashboard.py
# ECE9013 Panda Mission Control
# Original Mission + Adjustable Smooth A-B-C

import json

from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from threading import Event, Lock, Thread

from flask import (
    Flask,
    redirect,
    render_template_string,
    request,
    url_for
)

from pymoveit2 import connect

from mission_v3 import MISSIONS, execute_step

from smooth_abc import (
    SmoothSettings,
    parse_smooth_settings,
    run_smooth_abc
)

# ============================================================
# 1. Flask configuration
# ============================================================

app = Flask(__name__)

status_lock = Lock()
stop_requested = Event()

LOG_FILE = Path(__file__).with_name(
    "mission_history.jsonl"
)

SMOOTH_NAME = "smooth_abc_experiment"
SMOOTH_STEPS = 11

# ============================================================
# 2. Remember last selected parameters
# ============================================================

settings_state = {
    "last": SmoothSettings()
}

# ============================================================
# 3. Dashboard parameter definitions
# ============================================================

PARAM_FIELDS = [
    {
        "key": "nominal_speed",
        "label": "Nominal Speed",
        "unit": "rad/s",
        "min": "0.04",
        "max": "0.35",
        "step": "0.01",
        "help": (
            "Initial trajectory timing speed. "
            "Higher usually means faster, "
            "subject to limits."
        )
    },
    {
        "key": "max_speed",
        "label": "Maximum Joint Speed",
        "unit": "rad/s",
        "min": "0.10",
        "max": "0.50",
        "step": "0.01",
        "help": (
            "Velocity limit for the generated "
            "trajectory; not the speed of every joint."
        )
    },
    {
        "key": "max_accel",
        "label": "Maximum Joint Acceleration",
        "unit": "rad/s²",
        "min": "0.20",
        "max": "1.00",
        "step": "0.05",
        "help": (
            "Acceleration limit for "
            "the generated trajectory."
        )
    },
    {
        "key": "cartesian_step",
        "label": "Cartesian Planning Step",
        "unit": "m",
        "min": "0.002",
        "max": "0.012",
        "step": "0.001",
        "help": (
            "Spatial path discretization. "
            "Smaller is finer; this is not "
            "motor travel per command."
        )
    },
    {
        "key": "step_dt",
        "label": "Minimum Segment Time",
        "unit": "s",
        "min": "0.04",
        "max": "0.20",
        "step": "0.01",
        "help": (
            "Minimum initial time assigned "
            "to each short path segment."
        )
    },
    {
        "key": "sample_dt",
        "label": "Trajectory Sample Interval",
        "unit": "s",
        "min": "0.02",
        "max": "0.08",
        "step": "0.01",
        "help": (
            "Sampling resolution for the "
            "quintic trajectory; smaller "
            "means more samples and checks."
        )
    },
]

# ============================================================
# 4. Mission status
# ============================================================

status = {
    "running": False,
    "cancel_requested": False,
    "mission": "None",
    "step": 0,
    "total": 0,
    "result": "Idle",
    "message": "Choose a mission."
}

# ============================================================
# 5. Dashboard HTML
# ============================================================

PAGE = """
<!DOCTYPE html>
<html lang="en">

<head>

<meta charset="UTF-8">

<meta name="viewport"
      content="width=device-width, initial-scale=1">

<title>Panda Mission Control</title>

{% if view.running %}
<meta http-equiv="refresh" content="2">
{% endif %}

<style>

body {
    font-family: Arial, sans-serif;
    margin: 30px auto;
    padding: 0 16px;
    max-width: 880px;
    background: #fafafa;
    color: #20252b;
}

section {
    border: 1px solid #ddd;
    border-radius: 11px;
    background: white;
    padding: 20px;
    margin: 16px 0;
}

button {
    padding: 10px 18px;
    border: 0;
    border-radius: 7px;
    cursor: pointer;
    background: #286fd0;
    color: white;
    font-weight: bold;
}

button:disabled {
    opacity: 0.45;
    cursor: not-allowed;
}

select, input {
    padding: 8px;
    border: 1px solid #bbb;
    border-radius: 6px;
}

.experiment {
    border-color: #bdd0f0;
}

.hint {
    color: #626d79;
    font-size: 13px;
    line-height: 1.5;
}

.fields {
    display: grid;
    grid-template-columns:
        repeat(auto-fit, minmax(245px, 1fr));
    gap: 13px;
    margin: 18px 0;
}

.field {
    padding: 12px;
    border: 1px solid #e4e8ed;
    border-radius: 8px;
}

.field label {
    font-size: 14px;
    font-weight: bold;
    display: block;
    margin-bottom: 8px;
}

.field input {
    width: 120px;
    max-width: 65%;
}

.field .hint {
    margin: 7px 0 0;
}

.error {
    background: #fff1f0;
    color: #91271f;
    border: 1px solid #f2b6b1;
    border-radius: 7px;
    padding: 10px 12px;
}

.status {
    background: #f7f9fc;
}

.small {
    font-size: 13px;
}

</style>

</head>

<body>

<h1>Panda Mission Control</h1>

<!-- ===================================================== -->
<!-- Original Mission                                      -->
<!-- ===================================================== -->

<section>

<h2>Original Mission</h2>

<form action="{{ url_for('start_mission') }}"
      method="post">

    <label for="mission">
        Select Mission:
    </label>

    <select
        id="mission"
        name="mission"

        {% if view.running %}
        disabled
        {% endif %}
    >

        {% for name in missions %}

        <option value="{{ name }}">
            {{ name }}
        </option>

        {% endfor %}

    </select>

    <button
        type="submit"

        {% if view.running %}
        disabled
        {% endif %}
    >
        Start Mission
    </button>

</form>

</section>

<!-- ===================================================== -->
<!-- Smooth A-B-C Experiment                               -->
<!-- ===================================================== -->

<section class="experiment">

<h2>Quintic Trajectory Blending Experiment</h2>

<p>
    <b>
        A (grasp)
        →
        B (lift)
        →
        C_UP (transfer)
        →
        C (place)
    </b>
</p>

<p class="hint">
    Settings below apply only to Run Smooth A-B-C,
    not Full Workflow.
    Original mission commands and the three Terminal
    startup steps are unchanged.
</p>

{% if error %}

<p class="error">
    Parameter error: {{ error }}
</p>

{% endif %}

<form action="{{ url_for('start_smooth_abc') }}"
      method="post">

    <h3>Smooth A-B-C Parameters</h3>

    <div class="fields">

        {% for field in fields %}

        <div class="field">

            <label for="{{ field.key }}">
                {{ field.label }}
            </label>

            <input
                type="number"

                id="{{ field.key }}"
                name="{{ field.key }}"

                value="{{ values[field.key] }}"

                min="{{ field.min }}"
                max="{{ field.max }}"
                step="{{ field.step }}"

                required

                {% if view.running %}
                disabled
                {% endif %}
            >

            <span class="small">
                {{ field.unit }}
            </span>

            <p class="hint">
                {{ field.help }}
            </p>

        </div>

        {% endfor %}

    </div>

    <p class="hint">
        Safety checks remain enabled.
        Selected values are saved in
        smooth_abc_results/parameters.json
        after successful validation.
    </p>

    <button
        type="submit"

        {% if view.running %}
        disabled
        {% endif %}
    >
        Run Smooth A-B-C
    </button>

</form>

</section>

<!-- ===================================================== -->
<!-- Stop Button                                           -->
<!-- ===================================================== -->

<section>

<form action="{{ url_for('request_stop') }}"
      method="post">

    <button
        type="submit"

        {% if not view.running or view.cancel_requested %}
        disabled
        {% endif %}
    >
        Stop After Current Phase
    </button>

</form>

<p class="hint">
    This does not immediately interrupt
    an already executing trajectory.
</p>

</section>

<!-- ===================================================== -->
<!-- Status                                                -->
<!-- ===================================================== -->

<section class="status">

<h2>Mission Status</h2>

<p>Mission: {{ view.mission }}</p>

<p>Result: {{ view.result }}</p>

<p>
    Step: {{ view.step }} / {{ view.total }}
</p>

<p>
    Message: {{ view.message }}
</p>

</section>

</body>
</html>
"""

# ============================================================
# 6. Update mission status
# ============================================================

def update_status(changes):

    with status_lock:
        status.update(changes)

# ============================================================
# 7. Mission history
# ============================================================

def write_log(
    mission,
    event,
    step=0,
    detail=""
):

    record = {
        "time": (
            datetime.now()
            .astimezone()
            .isoformat(timespec="seconds")
        ),
        "mission": mission,
        "event": event,
        "step": step,
        "detail": detail
    }

    with LOG_FILE.open(
        "a",
        encoding="utf-8"
    ) as f:

        f.write(
            json.dumps(record) + "\n"
        )

# ============================================================
# 8. Run Original Mission or Smooth Experiment
# ============================================================

def run_job(name, smooth_settings=None):

    result = "Succeeded"
    message = "All steps completed."

    last_completed_step = 0

    try:

        write_log(name, "started")

        with connect() as robot:

            # --------------------------------------------
            # Smooth A-B-C Experiment
            # --------------------------------------------

            if name == SMOOTH_NAME:

                # Record current settings in mission history

                write_log(
                    name,
                    "parameters",
                    detail=json.dumps(
                        asdict(smooth_settings)
                    )
                )

                def report(number, detail):

                    nonlocal last_completed_step

                    last_completed_step = number

                    update_status({
                        "step": number,
                        "message": detail
                    })

                    write_log(
                        name,
                        "phase",
                        number,
                        detail
                    )

                run_smooth_abc(
                    robot,
                    report=report,
                    cancelled=stop_requested.is_set,
                    settings=smooth_settings
                )

                message = (
                    "Smooth A-B-C completed. "
                    "See smooth_abc_results."
                )

            # --------------------------------------------
            # Original Mission
            # --------------------------------------------

            else:

                steps = MISSIONS[name]

                for index, item in enumerate(
                    steps,
                    start=1
                ):

                    if stop_requested.is_set():

                        result = "Stopped"

                        message = (
                            "Stopped before the next step."
                        )

                        break

                    update_status({
                        "step": index,
                        "message": (
                            f"Executing: {item['type']}"
                        )
                    })

                    execute_step(
                        robot,
                        item
                    )

                    last_completed_step = index

                    write_log(
                        name,
                        "step_completed",
                        index,
                        item["type"]
                    )

                    if stop_requested.is_set():

                        result = "Stopped"

                        message = (
                            "Stopped after the current step."
                        )

                        break

    except Exception as error:

        result = (
            "Stopped"
            if stop_requested.is_set()
            else "Failed"
        )

        message = (
            f"{type(error).__name__}: {error}"
        )

        print(
            f"[MISSION] {name}: {message}",
            flush=True
        )

    finally:

        try:

            write_log(
                name,
                "finished",
                last_completed_step,
                result
            )

        except OSError as error:

            result = "Failed"

            message = (
                f"Could not save log: {error}"
            )

        update_status({
            "running": False,
            "cancel_requested": False,
            "result": result,
            "message": message
        })

# ============================================================
# 9. Launch mission
# ============================================================

def launch_job(
    name,
    total,
    smooth_settings=None
):

    with status_lock:

        if status["running"]:
            return False

        stop_requested.clear()

        status.update({
            "running": True,
            "cancel_requested": False,
            "mission": name,
            "step": 0,
            "total": total,
            "result": "Running",
            "message": "Connecting to MoveIt..."
        })

        # Remember the last selected parameters

        if smooth_settings is not None:
            settings_state["last"] = smooth_settings

    worker = Thread(
        target=run_job,
        args=(name, smooth_settings),
        daemon=True
    )

    worker.start()

    return True

# ============================================================
# 10. Render Dashboard
# ============================================================

def render_page(error=None, posted=None):

    with status_lock:

        view = status.copy()

        values = asdict(
            settings_state["last"]
        )

    # Keep entered values if validation fails

    if posted is not None:
        values.update(dict(posted))

    return render_template_string(
        PAGE,
        view=view,
        missions=MISSIONS.keys(),
        fields=PARAM_FIELDS,
        values=values,
        error=error
    )

# ============================================================
# 11. Home page
# ============================================================

@app.get("/")
def index():

    return render_page()

# ============================================================
# 12. Original Mission button
# ============================================================

@app.post("/start")
def start_mission():

    name = request.form.get(
        "mission",
        ""
    )

    if name not in MISSIONS:
        return "Unknown mission", 400

    launch_job(
        name,
        len(MISSIONS[name])
    )

    return redirect(
        url_for("index")
    )

# ============================================================
# 13. Smooth A-B-C button with parameters
# ============================================================

@app.post("/smooth-abc")
def start_smooth_abc():

    try:

        settings = parse_smooth_settings(
            request.form
        )

    except ValueError as error:

        return (
            render_page(
                error=str(error),
                posted=request.form
            ),
            400
        )

    launch_job(
        SMOOTH_NAME,
        SMOOTH_STEPS,
        settings
    )

    return redirect(
        url_for("index")
    )

# ============================================================
# 14. Stop button
# ============================================================

@app.post("/stop")
def request_stop():

    with status_lock:

        if status["running"]:

            stop_requested.set()

            status.update({
                "cancel_requested": True,
                "message": (
                    "Stop requested. "
                    "Waiting for current phase."
                )
            })

    return redirect(
        url_for("index")
    )

# ============================================================
# 15. Start Flask server
# ============================================================

if __name__ == "__main__":

    app.run(
        host="127.0.0.1",
        port=5000,
        debug=False,
        use_reloader=False
    )