# Robotic Milling with Chatter Prediction and Suppression

Which spindle speeds and depths a milling cut can hold without chatter, found three independent ways. Between 4,000 and 18,000 rpm the best speed cuts 4.2 times deeper than the worst.

The project is built in three parts:

1. **The cut**: regenerative milling forces on a two-mode tool tip, with stability from the averaged frequency solution, semi-discretization and time-domain simulation.
2. **The arm**: a six-axis robot with flexible joints, stability that depends on its posture, and the speed, posture and part placement for a whole contour.
3. **The defense**: active damping at the spindle nose, a chatter detector that changes the spindle speed, and stability on machines that differ from the model.

Project page: https://whoistristanwilson.com/robotic-milling/

## Part 1 Results

- Deepest stable cut 4.6 mm at 11,800 rpm, shallowest 1.1 mm at 4,000 rpm, highest removal rate 65 cm^3/min.
- Semi-discretization and simulation agree on 98.9% of 4,260 cuts. All three methods agree on 92.0%, short of the 95% target, because the averaged solution misses period-doubling chatter.
- At 5% radial immersion the averaged solution allows 14 mm where the limit is 3.2 mm.

## Part 2 and 3 Results

- On the arm the contour allows 0.53 mm at 10,000 rpm and 1.22 mm at 11,900 rpm. Choosing the posture along the way adds 3%.
- Moving the part to 1.1 m from the base allows 2.05 mm.
- The damper raises the shallowest limit from 1.2 to 3.5 mm.
- After an alarm, aiming for the tool's own frequency settles 102 of 126 chattering cuts. Aiming for the chatter's settles 50.
- At the planned depth 60% of 300 randomized machines stay quiet.

## Running It

```matlab
cd tests
runAllTests              % 12 tests, about 120 s
cd ..
addpath scripts
runStudy('map')          % a few minutes
runStudy('shallow')      % a few minutes
runStudy('cuts')
runStudy('posture')      % about 12 minutes
runStudy('placement')    % after posture
runStudy('uncertainty')  % after posture
runStudy('damping')
runStudy('detector')
runStudy('example')
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `+mill/defaultParameters.m`: every tunable value
- `+mill/+model`: tooth engagement, cutting directions and the tool's modes
- `+mill/+stability`: the averaged frequency solution and semi-discretization
- `+mill/+robot`: the arm's kinematics, inverse kinematics and the tool's dynamics on it
- `+mill/+sim`: the tooth-by-tooth simulations
- `+mill/+analysis`: the studies
- `tests`: the automated tests
