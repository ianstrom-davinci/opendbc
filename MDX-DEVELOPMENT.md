# 2022–24 MDX: offline development only

Base: [sunnypilot/opendbc 1ed5c23](https://github.com/sunnypilot/opendbc/commit/1ed5c2331c72d832ad39affeb09ad2eb684f75f6). No MVL dependency.

**Not a driving build.** The original `ACURA_MDX_4G` platform is marked passive, skips the Honda radar initialization and returns zero actuation and no controller messages. Do not fit this branch to a vehicle. Identification and firmware queries are separate from the controller; the entire application is not a listen-only CAN tool.

- The existing TJA encoder is exercised in memory on the classic alternate-brake variant. The stock steering envelope, speed limits, torque tuning, acceleration and pedal maps are unchanged. No new diagnostic permissions, fault resets, alert suppression or changes to `opendbc/safety`.
- `mdx_replay.py` is an offline observer, not a startup fix. Supply chronological acquisition batches, current car state, real safety readiness, independently recorded relay state and any relay timeout, plus separate marker and transmit evidence. Missing relay evidence cannot qualify a handoff. Silence, timestamps or markers alone cannot prove a mechanical transition, safe fallback or delivery. The timing constants are review hypotheses. A terminal fault requires a new observer for the next ignition cycle.
- `REPLACEMENT` describes the evidence observed to date, not successful or safe operation. All included fixtures are synthetic. No hardware, model inference or route data is required.

From this checkout with upstream dependencies installed:

```sh
python -m pytest -q opendbc/car/honda/tests/test_mdx*.py
python -m pytest -q opendbc/car/honda/tests opendbc/safety/tests/test_honda.py \
  opendbc/sunnypilot/car/honda/test_honda.py opendbc/car/tests/test_car_interfaces.py \
  opendbc/car/tests/test_platform_configs.py
```

Still required: original successful and failed start traces with independent relay evidence, review of real timing and fallback, bench and controlled validation, and a separately reviewed active design. Nothing here enables a live handoff.

## Offline evidence contract

Do not use a boolean, CAN silence, an inferred fault-free state or a retimestamped delivery as an independent relay or safety reading. The replay observer requires separately tagged, increasing acquisition sequences and timestamps for both sources; missing evidence cannot qualify a start. Only tests manufacture synthetic samples. The recorder must establish real provenance, clock alignment and physical relay status. The reader cannot authenticate a fabricated source. The 30 ms screen is deliberately restrictive and **not** a vehicle requirement. A lower-rate log is insufficient for this test; do not interpolate it to manufacture readiness.
