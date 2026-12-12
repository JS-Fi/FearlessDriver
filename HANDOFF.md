# Handoff
Päivitetty: 2026-12-12 · Claude · main = 0.4.27 (815d406) · PC = 0.4.25 (synkattu 12.12.)
GitHub: JS-Fi/FearlessDriver (JULKINEN, GPL-3.0). origin/main = 0.4.27-snapshot 3731863 (haara public); pre-releaset v0.4.26-dev ja v0.4.27-dev (testaamattomia dev buildeja). Push ja koodin PC-synkka vain pyynnöstä.
Ohjattu ajo: jarrut s12

## Työn alla
OHJATTU AJO "jarrut" (briiffi ~/.claude/state/ohjaa-jarrut.md). Jono 1–5 VALMIS: q133a lead flicker, q133b/c analyysi,
q103 vaiheet 1–2 (taso 30–150 %, mutkan yli-pito), q136 nurmi/sora-piennar, versio 0.4.25 + dokut.
Asiakas vastasi "Synkkaa PC:lle" → 0.4.25 synkattu PC:lle 12.12. Seuraavaksi asiakkaan ajo + hyväksymistestit.

## Tarkka jatkokohta
1. 0.4.26 VALMIS mainissa: q139 opetusportti (ed6de9e) + q138 hiekkapito/ABS-näyttö (merge acb6f47; Codex-katselmointi
   4 Serious korjattu 7ddd5e8/823bd65; koko Lua 2743/0, Python OK). Synkka odottaa: asiakas ei kotona 12.12. iltapäivä (PC ei saavutettavissa); synkka kun palaa ja lupaa
   (`bash tools/sync_mod.sh --checksum --exclude=.DS_Store`). Sitten asiakkaan ajo: hyväksymistestit 0.4.25 + 0.4.26
   (docs/acceptance-tests.md), sen jälkeen opeta (championi vaihtuu vasta kun crash-positiivisia ≥ 20).
   Worktree .claude/worktrees/agent-a5a3bbc82276af731 (haara q138-gravel-grip, mergetty) jää; poisto vain luvalla.
2. Asiakas 12.12.: pushattu + release ("testaamaton dev buildi"), ja "Ainakin q135 ja q133c voisi ottaa saman tien työn
   alle" → q135 (Codex, seniori katselmoi, 7720c33/cd67c4e) MERGATTU 9d56a82. q133c (bcf203f/a06e21c) mergattiin ja
   PERUTTIIN 29ec25c: Codex-katselmointi 3 Serious (etäisyyspito voi lykätä todellista jarrua), hyöty 8/85 lyhyttä jarrua;
   kirjattu q133-analyysin §7 loppuun. 0.4.27 VALMIS 815d406 (koko Lua 2746/0), pushattu + v0.4.27-dev
   (asiakas "Pushaa ja julkaise"). Asiakas: "Aloita q134" → KÄYNNISSÄ Sonnet High
   isolation-worktreessa (haara q134-standing-car, 4078e6e:stä): diagnoosi etki 002243 (25395 vl 0, evade reject empty/edge,
   71+61 s, teleportin jälkeen lost_control ×3) + 11.12. 24567 pass skip standing; korjaus jos selvä gate/bugi, muuten STOP +
   ehdotus. Raportin jälkeen: lue diffi, Codex-katselmointi (KELTAINEN: vain katselmointi), koko Lua, merge, 0.4.28. Muu jono: q132b, q134 (seisovan/kolaroituneen auton ohitus), q135 (line.HW_MAX kaistamäärän mukaan), q137 (kolarinupit opittaviksi,
   ensin loki), q103 vaihe 3 (alle 100 % rauhallinen puoli, docs/briefs/q103_level.md), q133c vahdin turhat (analyysi §7).
3. Seuraavan ajon lokista tarkista: `bend_over`-tapahtumat (tasolla > 100), `learn_obs skip=bend_over`, near-skipien mitat
   (e, need, wide, sx) nurmipientareilla, GE `mats`-eventin `cut`/`ms`/`sx` (pientareen hakubudjetti BUDGET_SHOULDER 3000).

## Hyväksymistestiohje 0.4.25 + 0.4.26 (englanniksi docs/acceptance-tests.md)
0.4.25: taso 100 % ajaa kuten ennen ilman kaukaisia äkkijarruja; 150 % osa mutkista kovempaa, ei hidastu jälkeen;
takaisin 100 % sama vauhti; nurmi/sorapientareen ohitus tasaisella, ei ojan/reunakiven/tolppien kohdalla.
0.4.26: hiekkatie 15 min ABS-autolla: muutaman selvitetyn liukuman jälkeen mutkanopeudet nousevat (loki slide_evidence),
jarrutus ei heikkene ajon mittaan (abs_evidence); asfaltti kuten 0.4.25; opeta-raportissa uusi taulukko.

## Laatuportit
Koko Lua 0.4.27-pohja 29ec25c: 2746/0 (q133c peruttu). Python 308 OK. Versiotestit 30/0.
Ei luajit-jäämiä.

## Tiedä tämä nyt
- Codex 12.12.: KELTAINEN (viikko 48 %, nollaus 14.12. 12:00). q103/q136 katselmoitu 2 kierrosta; hyväksytyt pienet jäännökset
  PROGRESS.md 12.12.
- Asiakas 12.12.: kolarit hyväksytään aluksi, malli oppii väistämään pikkuhiljaa (q137); 150 % = rohkeus josta opitaan rajat.
- Eka opetus 11.12. (data/learn/reports/20261211_235110.md): ei haastajaa, championi 77033289de4b jäi.
- Agenttien worktreet `isolation: worktree` leikataan origin/mainista → briiffiin `git checkout -B <haara> <main sha>`.
- Vasemmanpuoleinen liikenne: vownissa st.rhd == true. vown.lua/GE main.lua 200-local-raja → VEH.*/M.*.
- Testit: `tools/run_lua_tests.sh -j 6 [moduulit]` (moduuli = tiedostonimi test_*); Python `python3 -m unittest discover -s tests`.
  Ei `pkill -f`, ei paljasta luajitia. Worktreet: poisto vain luvalla. 11.12. illan ajon havainnot: PROGRESS.md 12.12.
