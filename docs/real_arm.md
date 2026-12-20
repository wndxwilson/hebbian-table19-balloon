---
icon: lucide/plug
---

# Real arm

!!! danger "Not tried yet"
    Keep a hand on the power switch. These steps are for the cup demo.

1. Calibrate with the `so101 setup` tool, or reuse a LeRobot calibration
   (`third_party/rua/docs/so101-calibration.md` and `hardware.md`). The skills assume RUA's soft gripper.
2. Measure your cups and edit the top of `demos/cups/layout.py`. Put a 30 mm blue sticker on each cup's base.
3. Fix the overhead camera in place, name it `overhead` in RUA, and put its measured position in
   `demos/cups/layout.py`. The cup finder is only as accurate as this number.
4. Start the RUA server, then `pixi run real`. It moves at about a third of the simulator's speed.
5. Place one cup, measure how far off it landed, and set `SLIP` in `demos/cups/layout.py`.

## Two arms

Also put both in one RUA controller, named `left` and `right`, with the base positions from
`sim/pair.toml`. Measure the second base carefully and correct `BASES` in `demos/cups/layout.py` and the RUA profile:
an error there moves every cup that arm places. Both arms need the soft gripper, or `so101/ik.py` needs the other
gripper's finger measurements. Then run `pixi run real --arms 2`.
