# q122: pass with momentum (the run), right after q117

Customer 7.12. 19:28, took over the same Covet (turbo, no ABS) on the same two-way roads: "I already made more passes in a few minutes than it had in there".
Data: 183105, ge_t 5306-5587 (w_* events), against the AI on the same asphalt, ge_t 3900-5170.

| | AI, 21 min | The owner, 4.7 min |
|---|---|---|
| cars passed | 3 of 29 starts | about 32 cars |
| surplus speed when he leaves the lane | 0-15 km/h | median 84 km/h (25 % under 47, up to 167) |
| gap when he leaves the lane | 25-45 m | median 37 m; from following 3-20 m |
| speed beside the car | 70-90 km/h | 105-198 km/h |
- Two contacts with damage in his 33 logged passes; 22 judged clean.
- He hardly ever settles behind a car: he arrives fast, chooses far ahead, goes by in 1-2 s, often several cars in one go, and needs the oncoming lane
  only for a moment. The AI brakes to the lead's speed first and then needs 6-10 s beside it; most of its passes end in "back".

Wanted: coming up to a slower car the AI plans the pass from its PRESENT speed while still far away (4-8 s before), and as long as the plan holds it does not
lift. It slows only when the plan fails, at the latest point where braking behind the lead (or its moving gap) still fits with the real
braking. Between the two it keeps its speed, not the comfort target. After a pass it stays fast and takes the next car the same way. A short wait for an
oncoming car: ease off early and a little so that the car arrives with surplus speed just after it has gone by. Absolute limits as today: oncoming
cars, sight, the last braking point.
First find out from the AI's log what makes it slow: guard.comfort (target within 2 g*), leadStop, the pass plan's horizon (track 60 / 298 m), "gain", the sight
need, the model's "wait", probes that come too late at high closing speed. Then the smallest change.

To be learned later (customer 7.12. 19:35: the risk of a crash is real, "that is exactly why I hope the neural network will in the end develop itself and adapt to
different cars and conditions"): build the boldness as ONE value per approach (how late the car gives up and brakes: the margin before the last braking
point, with an absolute minimum in code), log it with the surplus speed and the outcome. Data mode draws it as q109 C's flex and q118's gap.

Oncoming cars (customer 7.12. 19:40: "you can also go in front of an oncoming car, if it is clear that you get out of its way before the crash"): a seen oncoming car is
no refusal in itself. The limit is the time: the car is back in its lane (or wholly clear of the other's way) before they meet, by the real
speed and acceleration, with a time margin. The margin is the second learnable value (today's onc_t in the rows; absolute minimum in code, about 0.5 s;
the oncoming car assumed to keep its speed or speed up a little). Check what today's reserve / sight checks ask beyond that and take out what is
only worst-case caution. An oncoming car that cannot be seen yet (a bend, a crest) stays a matter of the sight need.

Codex review of q117 (7.12.): VEH.passFarSkip can put off an abort until braking back behind the lead no longer fits (30 against 20 m/s, 13 m, 4 m/s^2:
needs 12.5 m). With a large surplus speed decide at the last point where the way back fits: abort there, or go on for good; never abort after it
while going on is the better way out.
