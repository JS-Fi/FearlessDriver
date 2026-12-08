# q91 — ~3 Hz steering flutter (not merged yet)

Cause (beamtal log 6.12., see q90 brief for the log): the rear slip angle betaR (vown.lua slideWeight) jitters
sample to sample (±0.6–0.9° at 9–11 m/s, up to ±6° braking 10.8 → 0 m/s) and feeds pursuit's beta and
C.courseError raw → k ±0.007 on a straight (cmd ±0.05), ±0.02 at low speed.

Tried 6.12. (all failed integration tests, NOT merged):
1. C.betaTrack low-pass tau 0.45 s, weight 0 below 3 m/s … 1 at 8 m/s, both terms → 5 failures (pass S shoulder
   0.56 m, swerve side gap, gravel run, q88 turn off road, gravel counter-steer). Low-speed beta in a turn is the
   body's real attitude, not noise.
2. Unweighted filter, raw while slide > 0 → q88 + counter-steer fixed; pass S, swerve side gap 0.42 m, gravel left.
3. tau 0.2 s → worse: X-C1 passes contact an oncoming car (chaotic sensitivity of manoeuvres).
Next idea: filter only in steady line following (no pass/evade/guard manoeuvre, small |k_path| change, slide 0), or
filter only the small-amplitude part (soft deadband around the filtered value), and compare the flutter metric
(≥ 3 reversals/s with swing ≥ 0.12 in input.steering) on the log's episodes 17:28:27 and 17:25:42.

Helper and tests of attempt 1 (control.lua + tests/lua/test_control_flutter.lua):
```diff
diff --git a/mod/fearless_driver/lua/common/fearless/control.lua b/mod/fearless_driver/lua/common/fearless/control.lua
index 45a9398..4094cf2 100644
--- a/mod/fearless_driver/lua/common/fearless/control.lua
+++ b/mod/fearless_driver/lua/common/fearless/control.lua
@@ -131,6 +131,33 @@ function M.courseError(fx, fy, tx, ty, betaR)
   return atan2(fx * ty - fy * tx, fx * tx + fy * ty) + num(betaR, 0)
 end
 
+-- The rear slip angle betaR (rad, right +) as the tracking terms see it (q91):
+-- low-passed and faded out at low speed. Raw betaR = atan(lateral speed / u)
+-- of the rear axle jitters by +-1 deg sample to sample on a straight (physics
+-- vibration, 3 Hz in the log of 6.12.) and by +-3 deg while braking below
+-- ~10 m/s, where it is no slip but body motion over a small u. It enters
+-- twice: pursuit's beta (a shift of alpha, 2 beta / d in kCmd) and the
+-- course error (2 zeta w beta / v): +-1 deg meant +-0.007 1/m of kCmd at 9
+-- m/s (+-0.05 steering input, "the wheel flutters"), +-3 deg at 4 m/s with
+-- the 6 m look-ahead floor +-0.02. The real slip of a bend (R 30 at 3.7
+-- m/s^2: 2.4 deg for seconds) is slow, so a 0.45 s lag does not matter, and
+-- below BETA_V0 there is no tyre slip to correct for. The slide's own
+-- countersteer takes the raw betaR in vown. Returns the filter state (hand
+-- it back as prev) and the weighted value for the two terms.
+M.BETA_TAU = 0.2 -- s
+M.BETA_V0, M.BETA_V1 = 3, 8 -- m/s: no weight up to V0, full from V1
+function M.betaTrack(prev, beta, v, dt)
+  beta = num(beta, 0)
+  local f = num(prev, nil)
+  if f == nil then
+    f = beta
+  else
+    f = f + (beta - f) * (1 - math.exp(-clamp(num(dt, 0), 0, 1) / M.BETA_TAU))
+  end
+  local w = clamp((num(v, 0) - M.BETA_V0) / (M.BETA_V1 - M.BETA_V0), 0, 1)
+  return f, f * w
+end
+
 -- Understeer K (s^2/m^2) of G(v) = G0 / (1 + K v^2), learned from input s,
 -- forward speed u (m/s) and yaw rate r (rad/s, right +) by recursive least
 -- squares with forgetting on the steady-state relation G0 s u - r = K u^2 r
```
