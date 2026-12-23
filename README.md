# MiniSumo Simulator

**[Play the browser demo](https://marcoguereca.github.io/MiniSumo-Simulator/)** · [Motion model](sumo_model.py) · [Tests](test_model.py)

Practice mini sumo driving on a 77 cm ring. Adjust the track width and motor power to see how quickly a differential-drive robot turns and how much room it needs to recover near the edge.

Developed by Marco Güereca with AI assistance for DELTA Robotics Team, Universidad Anáhuac.

## Two ways to practice

| | Browser | Desktop |
| --- | --- | --- |
| Setup | Open the demo | Python, NumPy and Pygame |
| Opponent | Pursuit bot | Bot or second player |
| Controls | Arrows or touch | Keyboard and settings panel |
| Parameters | Power and track width | Mass, wheel radius, track width, speed and names |
| Match | One round | First to two points |

## Desktop setup

From the repository root, create and activate a virtual environment with Python 3.12. On Windows PowerShell:

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py
```

On macOS or Linux, use `python3 -m venv .venv` and replace the Windows executable path with `.venv/bin/python`. Run from the root so the logo is available. The music track is optional. Local changes to robot settings go into `config_sumo.json`.

| Key | Action |
| --- | --- |
| Enter or Space | Leave the start screen |
| Arrow keys | Drive and turn |
| P | Toggle automatic pursuit |
| B | Switch the opponent between bot and player |
| W A S D | Move the second player |
| R | Restart the match |

## Model and validation

The desktop model steps at 1/60 s, applies a first-order wheel response, and uses the difference between wheel speeds to calculate yaw. A robot loses when its center crosses the outer radius of 0.385 m. Both versions simplify contact and traction.

The original project referenced TITAN v4. The desktop configuration defaults to `Mark11_Hercules`, 485 g, a 14.5 mm wheel radius and 54 mm track width. These settings are editable. No measured calibration against either physical robot is claimed.

Run `python -m unittest -v test_model` with NumPy installed. The six tests cover forward motion, turning in place, zero power, the ring boundary, opponent exit and reset. They exercise the Python model independently of the display. The browser version is a separate JavaScript implementation.
