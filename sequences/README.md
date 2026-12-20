# Recorded sequences

The dashboard's **Save sequence** button writes `fail-push.json` for Sequence 1,
`pick-and-place.json` for Sequence 2, and `sequence-3.json` and
`sequence-4.json` for the other slots.
Select a sequence in the dashboard to load its file.
**Reset sequence** removes the selected file.

Each file contains the arm actions, their step numbers, pauses, and the arm
configuration identities used when recording. The dashboard checks the live
arm configuration again before playback.
