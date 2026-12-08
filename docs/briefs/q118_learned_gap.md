# q118: the following gap is learned (after q117)

Customer 7.12. 18:20: "Could that be one more thing to learn? A 'safety' gap to the car ahead that suits the speed. Perhaps more like a BMW driver."
- One value per lead from q117: the wanted time gap (default about 0.5 s; absolute range in code about 0.3-1.2 s, at least 5 m).
- Data mode draws it per lead: the rule 1/2, else one of 0.35 / 0.5 / 0.7 / 1.0 s with a logged probability (as q109 C's flex).
- Outcome row per lead: contact or damage, the hardest braking, the least gap, time behind the lead, whether the pass started and got done and how
  long it took, how the episode ended (passed, lead gone, owner took over).
- Inputs: own speed, lead's speed and braking, the car's braking and acceleration, surface grip, sight, one-way or two-way road.
- Aim: the least time lost, contacts costed as in q109. The owner's own gaps behind leads (w_* rows) as extra rows.
- Training offline only, as for the pass model; the absolute range stays in code.

Codex review of q117 (7.12.): a car without ABS on loose ground or downhill may brake clearly worse than the lead, and leadA is scaled with the own
share, so its gap does not grow (guard leadDecel, vown leadStep). Let the learned gap see the own braking against the surface's. Also check in game
logs whether a lead braking at about half its ability makes a full-brake pulse (leadDecel f 0.5 moves the stop point about 10 m at 20 m/s).
Game log 201806 (ee1fa40): the steady gap is 0.88 s in the median (0.77-1.14), not 0.5 s (24 m at 28 m/s, equal speeds). Find out why (gMin / readyGap, stopCap
below leadA through heat or the measured deficit, the rise filter).
