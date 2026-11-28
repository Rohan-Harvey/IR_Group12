# Vehicle control check

I checked the vehicle settings in `config/limo.json` and used the speed log from scenario 4 of v0.7.2 to verify that the car stopped before changing from reverse to forward.

The configured wheelbase is **1.865 m**, measured between the front and rear axles. The steering limit is **0.45 radians**, approximately **25.8°**.

The decision log (`decisions.jsonl`) places the scenario 4 manoeuvre between **229.390 s and 239.000 s**. Within that interval, three consecutive readings from the measured speed column (`odom_v`) in `run.csv` show the direction change:

| Simulation time | Measured speed | Movement |
|---:|---:|---|
| 234.400 s | −0.014 m/s | Reversing |
| 234.675 s | 0.000 m/s | Stopped |
| 234.917 s | +0.035 m/s | Moving forward |

**Result: Pass.** The middle reading was exactly `0.0` in the log, confirming that the car came to a full stop before moving forward in this run.
