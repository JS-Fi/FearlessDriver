# q139: learn gate after the 12.12. runs (analysis, no code change)

Reports: data/learn/reports/20261211_235110.md, 20261212_103850.md (dry), 20261212_104035.md. Diagnosis by an
independent read-only review, numbers recomputed in memory; key points spot-checked (gate.py:18, train.py:283-288).

1. **No leak.** Champion 77033289de4b (format 1, mfv 1, internal id 64e330e5d0d0) is byte-identical to the weights
   file of commit 4298164 (7.12. 01:38); every held-out session is from 11.-12.12., after it. The comparison is fair.
2. **wait head (report only, not gated: gate.py:18 GATED_HEADS = crash, done).** The metric is squared error on the
   log1p(seconds) scale (the report calls it "log loss"). The kind is chosen on unshifted CV scores, but the exported
   head carries the Duan mean shift (train.py:194-201, 288), and the gate scores the shifted prediction. Removing only
   the challenger's shift: 2.503 -> 1.288, 2.364 -> 1.545, 2.593 -> 1.582, all below the champion (1.80-1.91). Last
   run: shift moved the challenger's mean prediction 12.64 s -> 25.64 s; actual mean 13.30 s; champion constant 15.55 s.
   A deployed challenger would overstate waits about 2x (Model.choose compares go against wait cost).
3. **crash (last rejection).** Held-out had 0 crashes in 111 scored rows (4 owner crash rows lacked the inputs both
   models need); training had 19 positives of 761, one short of the 20 needed for the linear head, so the challenger
   was a constant 2.62 % against the champion's linear mean 1.11 %. The 5 % rule fired on a sample that only says which
   model gives non-crash rows a lower risk. The run before (3 scored crashes) the challenger won crash 0.1254 vs 0.1532.
4. **Found champion re-registered every run.** data/learn/models/ and state.json are missing; the found champion is
   added to the in-memory plan, but unchanged and dry runs end before saving and the registry is committed only after a
   deploy (auto.py:122, 297; learn_after_drive.sh:132).

Minimal fix proposal: (a) crash comparison inconclusive (not "worse") when the shared held-out rows have no crash,
report scored / dropped crash counts; (b) fit or cap the wait shift on held-out-like data (or drop it), name the metric
log-scale squared error and show mean predicted vs actual seconds; (c) persist the found champion's metadata on
unchanged runs too, and hold out only sessions after its proven training cutoff.
