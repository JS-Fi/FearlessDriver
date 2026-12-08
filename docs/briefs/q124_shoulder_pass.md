# q124: pass on the right over the shoulder, also on two-way roads (after q122)

Customer 7.12. 19:52: "yes, passing over the shoulder goes in". 40 of his 97 passes in 183105 (ge_t 5306 on) went by on the near side (side "near": right,
over the shoulder, d 4-7 m on a road of hw 3.3), 3 with damage.
- Driving: a pass option on the near side when the shoulder (paved or level, surveyed: edge probe, matext, radar; hw + room >= the car and a small gap)
  lasts for the whole pass plus the way back. No oncoming lane needed: no sight need for oncoming cars; the risk is the ground, posts, fence ends (q120's
  test), side roads, a car that drifts right. Same momentum rules as q122. Today: pass mode "oncoming" passes left only; evader has shoulder candidates.
- Data: rows with side "near" get their own kind of option (side as an input or an own head), judged clean by damage and lost control, not by leaving the
  road. Today brain/learn uses only side "far". The AI's near passes log the same fields.
- Data mode draws the side where both fit. Never the median side of a one-way road.
