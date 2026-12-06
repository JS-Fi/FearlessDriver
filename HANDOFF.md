# Handoff
Päivitetty: 2026-12-06 ~18:00 · Claude · main 7939475 (+ handoff-commit) · PC = 0.4.19, repo = 0.4.20
Ohjattu ajo: q0420 s5 (briiffi ~/.claude/state/ohjaa-q0420.md) — VALMIS
GitHub: JS-Fi/FearlessDriver (JULKINEN, GPL-3.0). origin/main = 921f240 (0.4.16-snapshot). Push vain pyynnöstä.

## Työn alla
Ei mitään. Versio 0.4.20 valmis repossa, odottaa asiakkaan PC-synkkaa ja pelitestiä (luvalla).
Sisältö: mutka sivukaltevalla tiellä (bfadbc1), datatilan kohde eteenpäin (1b40f89), overtakes LHT (d45bd56),
ohitusten rohkeus q77 (228b7b8), kapea kohtaaminen hidastaen q78 (50b0900, 8934a25), kokeilutila q82 (de1ec4e),
katselmointikorjaukset q86 (b6bfdfd), versio (7939475). Hyväksytyt riskit: PROGRESS.md → Loki 2026-12-06 ilta.

## Tarkka jatkokohta
Asiakkaalta: lupa PC-synkkaan + pelitesti docs/acceptance-tests.md §0.4.20 (5 testiä). Datankeruu NN-mallille
(4–6 × 30 min, ≥ 3 autoa, Earth). Pelitestin jälkeen: lue loki, bad-merkit → jono. Seuraava kehityskohde asiakkaan
prioriteetin mukaan (ehdokkaat 79, 83, 85 alla).

## Jono (avoimet; yksityiskohdat PROGRESS.md → Loki)
79 [ ] ohitus jää vastaantulokaistalle: lock none whyB brake v 33 + evade keep `unprojected` → guard täysjarru (merkki 8)
80 [ ] turn_room `legs`/`step` (tarkista dzMax:n jälkeen); datatila start_failed ×3 0,3 s:ssa → give_up (ei backoffia);
   risteyksen yield-täysjarru → peräänajo (merkki 5); run start nopeudessa ohjauksenoton jälkeen → turn park (merkki 9)
81 [?] peli jäätyi 13:00 (Earth odotti lohkoa 46 s); seuraavalla kerralla CPU-tila ennen sulkemista.
83 [ ] piennarohitus nearside (asiakas: "aina kun mahtuu"): evader src pass, shoulderGround(dir nearside), Δv ≤ 15,
   v ≤ 25 päällystämättömällä, ei jakoviivan ylitystä, abort jos lead siirtyy reunaan
85 [ ] q78 jäljelle: (i) guard jarruttaa seisomaan ~5,6 s vastaantulijan leikatessa sisään (ii) liikkuvan
   vastaantulijan envelope pitää stopin vaikka room-0 purettu (iii) seisova vastaantulija class "stopped" → narrowStop
   ei koske. Hug jää ~0.26 m reunasta. (iv) q86: mahtuvan jonossa olevan B:n ei-pysäytys-haaralle oma testi.
84 [ ] Q3 "close up when only div holds" (ohitus: aja lähemmäs, kun vain divider-etäisyys estää)
70 [ ] mutkakosketukset muurissa (Italia) · 71 [ ] väärät `obstacle`-pysäköinnit (evade `long`)
74a [ ] guard.lua ~897 lead-seinän sisällä tavoite leadin nopeus · 74d [ ] evade-plan samassa esteklusterissa
75b [ ] vanha ikkuna, kun uusi 'line' hw_n 0 · 75c [ ] pass.lua M.edge(v) kytkentä · 73b-iii [?] pass prep nuoresta
62 [~] FPS-piikit · 57A · 59 · 56 · 54/38 · 47 · 49 neuroverkkopolku · 43 · 35 · 34/27/33/32/29/30/31

## Laatuportit
b6bfdfd: koko Lua 2371/0 · 7939475: test_ge_smoke + test_link 30/0 · Python 171 OK · ei luajit-jäänteitä.

## Tiedä tämä nyt
- Vasemmanpuoleinen liikenne Englannissa: oma kaista d ≈ −1.65, passing side +d (pass.lua `rhd`).
- GitHub-julkaisu = snapshot (`git commit-tree "main^{tree}" -p origin/main`), vain pyynnöstä; tarkista polut ennen.
- Koko Lua-sarja `tools/run_lua_tests.sh -j 6` (~10 min, aja taustalla); älä muokkaa Luaa sarjan aikana.
  vown.lua/main.lua 200-local-raja → VEH.*/M.*. Python: `python3 -m unittest discover -s tests` (ei pytestiä).
- Ei `pkill -f`, ei paljasta luajitia. Worktreet: poisto vain luvalla. `_common.sh` vaatii bashin.
