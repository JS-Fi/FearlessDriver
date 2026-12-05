# Handoff
Päivitetty: 2026-12-05 ~21:00 · Claude · main 510861e (+ tämä) · PC = 0.4.14 (0.4.16 EI synkattu)
Ohjattu ajo: ei käynnissä. 5.–6.12.: sub-agentit Sonnet, Codex tappiin (1 nollauskrediitti jäljellä).
GitHub: JS-Fi/FearlessDriver (private, GPL-3.0). origin/main 8a1d57c sisältää vielä docs/img-kuvat (poistettu mainista 90d8528). ODOTTAA asiakkaan lupaa: force push yhdeksi snapshotiksi LICENSE-commitin 52011c4 päälle + release v0.4.16-alpha uudelleen uuteen committiin (sama zip dist/fearless_driver_0.4.16.zip, notes scratchpadissa → kirjoita uudelleen CHANGELOGista). Vaihtoehto: tavallinen push (kuvat jäävät historiaan).

## Työn alla
Versio 0.4.16 alpha (60 kustannusprofilointi + 51C) mainissa ja GitHubissa. Seuraava bump: main.lua, log.lua, link.lua,
test_ge_smoke, test_link + CHANGELOG.md, docs/acceptance-tests.md, README §14 (ENGLANNIKSI, ei Rajalla-nimeä). Releaset alpha.

## Tarkka jatkokohta
0. GitHub-päätös yllä (force vs tavallinen push). README nyt: Installation and usage, yleinen pelikone, brain/ = live-loki + analyysi.
1. Kun asiakkaan pöytäkone on käytössä: kysy lupa synkata (`tools/sync_mod.sh`), pelitesti, lokit `tools/fetch_logs.sh`.
   Analyysi: `python3 -m brain.acceptance.cost data/pc/logs` (FPS-syy: manual vs own, osiot), `brain.acceptance.maneuvers`
   (51B/51C lat_peak, blend_t), `laps`, `meets` (53: jääkö 18–24 m/s:n katto päälle).
2. Jono ilman PC:tä: 57A risteyksen suun huone (KRIITTINEN Codex-katselmointi), 56 env-kolariluokka, 54/38.

## Jono
60 [x] 0cf4b5b `cost`-rivit 10 s välein (side veh/ge, driver, fps, osiot, lokin rivit/tavut). Vain mittaus.
51C [x] a0ac4c5 pass_back kaarevuusraja: vapaa vastaantulokaista tai ttc ≥ 3 s; back now/urgent välitön; katkeaa heti.
   pass_out mitattu < 4 m/s² kaikilla fps → ennallaan.
57A [ ] Risteyksen suun huone: narrowSpan/narrowRoom lukee reitin keskiarvo-hw:n; junctionCut vain ei-lane-ikkunassa ja
   L3B_CUT=false. Ehdotus: `p.junction`-näytteillä raja leveämmäksi min(mxL/mxR yli hw, CUT_MAX), kun cornerClear todistaa.
59 [ ] (matala) ~300 km/h katto · 56 [ ] Earth-tien latausvirheiden kolarit → `env` · 54/38 [ ] risteykset tiukkoja
47 [ ] 0.4.12–0.4.14 pelitestit · 49 [~] neuroverkkopolku · 43 [~] meet_free_gap varjosta käyttöön pelidatan jälkeen
35 [ ] pyörähdyksestä toipuminen · 34 oppimissuunnitelma · 27/33 0.4.8 · 32/29/30/31 myöhemmin

## Laatuportit
main a0ac4c5: koko Lua 2268/0 · Python unittest 131 OK · e6a4ed6: test_units 9/0 (vain polku-/konenimimuutos).

## Tiedä tämä nyt
- **GitHub-julkaisu = snapshot, ei historiaa:** `git fetch origin && pub=$(git commit-tree "main^{tree}" -p origin/main
  -m "...") && git branch -f public $pub && git push origin public:main` — vain asiakkaan pyynnöstä. Ennen: tarkista
  `git grep -nIE "/Users/|/private/tmp|claude-501|bazzite"` = 0 ja ettei data/, reference/, tools/local.env ole puussa.
- SSH GitHubiin toimii (avain lisätty 5.12., host key tarkistettu).
- **Codexin kirjoitusoikeus = Claude-session nykyinen työkansio käynnistyshetkellä** (cd voi siirtää sitä).
- Budjettiskriptin välimuisti voi jäädä vanhaksi nollauksen jälkeen: `python3 ~/.claude/hooks/codex-resets.py refresh`.
- Koko Lua-sarja `tools/run_lua_tests.sh -j 6` (~10 min). Älä muokkaa Lua-tiedostoja, kun sarja ajaa samassa puussa.
- Ei `pkill -f`, ei paljasta luajitia. Worktreet (q53, q51b, BeamNG_AI_Kaahari-q53, agent-*, *-048…): poisto vain luvalla.
