---
icon: lucide/cup-soda
---

# Cups demo

Two arms build a cup pyramid, check every cup, and rebuild when someone knocks one off. Works in the simulator, also with
one arm (`--arms 1`).

![Two arms finishing the pyramid](images/cups.jpg)

## How the two arms share the work

The arms stand 60 cm apart with the pyramid halfway between them. Each has its own supply and fetches on its
own side. Only one hand at a time may be at the pyramid: while one arm places, the other waits above its next
cup. It picks that cup up as soon as the first arm's cup is down, so both hands are never over the pyramid.

If an arm fails six times in a row or loses power, the other finishes alone. A dead arm that lies close to
the pyramid stops the build until someone has turned it aside.

A picked-up cup slides out of the soft gripper within a few seconds. A cup held longer than 4 seconds, for
example through a Stop, is put down and picked up again.

## When a cup is knocked off

The arms put down what they hold, look again and rebuild. A single fallen cup that lies well clear of the
pyramid is stood back up or moved aside. With more, or one leaning on the pyramid, they ask "please take
the fallen cups away" and carry on by themselves once someone has. Keep spare cups in both supplies.

`pixi run trial` includes a pretend person who answers those requests. Add `--alone` to leave them
unanswered, `--stops 3` to press Stop at random moments, or `--lose left` to cut an arm's power.
