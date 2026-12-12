# Handoff
Päivitetty: 2026-12-12 · Claude · main = 0.4.29 (0497f5e, paikallinen) · PC = 0.4.25 (synkattu 12.12.)
GitHub: JS-Fi/FearlessDriver (JULKINEN, GPL-3.0). origin/main = 0.4.27-snapshot 3731863 (haara public); pre-releaset v0.4.26-dev ja v0.4.27-dev (testaamattomia dev buildeja). 0.4.28 ja 0.4.29 EI pushattu. Push ja koodin PC-synkka vain pyynnöstä.
Ohjattu ajo: jarrut s14

## Työn alla
OHJATTU AJO "jarrut" (briiffi ~/.claude/state/ohjaa-jarrut.md). q134 → 0.4.28, q134b → 0.4.29 VALMIS (paikallinen).
Odottaa asiakasta: push/release 0.4.28+0.4.29 ja PC-synkka (ei vielä vastattu).

## Tarkka jatkokohta
1. 0.4.29 VALMIS: q134b seisontaeskalaatio (asiakas "Yes, all 3"), merge 8be90e0 + 25bad90 + korjaukset 0c6f01f/0497f5e,
   versio 8e1e38b. Taso 1 (+8 s yli stuckWaitin): vanhan staattisen esteen marginaali squeeze-gapiin + squeezeV, flip
   (toinen puoli) vain jos mitattu (flipOk) ja linja pysyy omalla puoliskolla (VEH.flipCrosses kaikissa päätöksissä);
   taso 2 (+15 s): piennarvara +0,4 m (CN.EDGE_EXTRA), maaluotain päättää. Loki `evade_escalate`. Commitissa esc_reset.
   Codex: 3 kierrosta, kaikki Serious suljettu. Koko Lua 2768/0, Python OK.
   Taso 3 (ryömi ≤ 0,5 m esteen yli) EI tehty: tutka ei mittaa esteen korkeutta (säteet 0,5/1,0 m) → jonoon q134c.
2. 0.4.28: q134 poikittainen seisova auto = "same"-este (32ba192) + crossYields (risteyksen väistettävä/pysäköity).
3. Push + release (v0.4.28-dev/v0.4.29-dev, snapshot `git commit-tree main^{tree} -p origin/main` + Co-authored-by
   Claude, haara public, `git push origin public:main`, `gh release create … --target main --prerelease`) vain luvalla.
   Synkka PC:lle kun asiakas kotona ja lupaa (`bash tools/sync_mod.sh --checksum --exclude=.DS_Store`), sitten ajo:
   hyväksymistestit 0.4.25–0.4.29 (docs/acceptance-tests.md), sen jälkeen opeta.
4. Muu jono: q134c (esteen korkeusmittaus → ryömintä), q132b, q137 (kolarinupit opittaviksi, ensin loki), q103 vaihe 3
   (docs/briefs/q103_level.md), q133c vahdin turhat (analyysi §7), teleportin jälkeinen lane_entry (lost_control ×3, GE recover).
   Seuraavan ajon lokista: evade_escalate, flip_divider/esc_reset, bend_over, near-skipien mitat, GE mats cut/ms/sx.
   Worktreet agent-a5a3bbc…, agent-a261615…, agent-a73f433…, agent-a314765… (mergetty) jäävät; poisto vain luvalla.

## Hyväksymistestiohje (englanniksi docs/acceptance-tests.md)
0.4.25: taso 100 % kuten ennen, 150 % mutkat kovempaa; nurmi/sorapientareen ohitus tasaisella.
0.4.26: hiekkatie ABS-autolla mutkanopeudet nousevat liukumien jälkeen; opeta-raportissa uusi taulukko.
0.4.27: 2+2-tiellä koko oma puoli käytössä mutkissa. 0.4.28: poikittain kolaroitunut auto ohitetaan muutaman s seisonnan
jälkeen; risteyksessä pysähtynyttä poikittaista odotetaan kuten ennen. 0.4.29: kapealla hiekkatiellä seisovan auton
takana ~10–20 s jälkeen tiukempi ohitus tai leveämpi piennar (loki evade_escalate); liikkuvassa liikenteessä ei muutosta.

## Laatuportit
Koko Lua 0.4.29 0497f5e: 2768/0. Python 308 OK. Ei luajit-jäämiä.

## Tiedä tämä nyt
- Codex 12.12. ilta: VIHREÄ (viikko 11 %, nollaus 19.12.). Asiakas: kolarit hyväksytään aluksi (q137); 150 % = rohkeus.
- Agenttien worktreet `isolation: worktree` leikataan origin/mainista → briiffiin `git checkout -B <haara> <main sha>`.
- Vasemmanpuoleinen liikenne: vownissa st.rhd == true. vown.lua/GE main.lua 200-local-raja → VEH.*/M.*.
- Testit: `tools/run_lua_tests.sh -j N [moduulit]` (N ≤ moduulien määrä, muuten tyhjä worker → exit 1);
  Python `python3 -m unittest discover -s tests`. Ei `pkill -f`, ei paljasta luajitia.
