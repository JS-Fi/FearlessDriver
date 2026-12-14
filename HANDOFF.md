# Handoff
Päivitetty: 2026-12-14 (s49) · Claude · main = 0.4.39 (c3b79d30) + docs · PC = 0.4.36 (synkka odottaa)
GitHub: JS-Fi/FearlessDriver (JULKINEN, GPL-3.0). origin/main = 0.4.29-snapshot 7ccf12c. Push vain pyynnöstä (0.4.30–0.4.39 ei vastattu).
Ohjattu ajo: jarrut s49

## Työn alla
Ei mitään: 0.4.39 valmis (q165b + q156n + q156o). Odottaa asiakkaan vastausta (KYSYMYS s49).

## Hyväksymistestiohje asiakkaalle (0.4.39, suomeksi)
1. Kaistanvaihdot ja ohitukseen lähtö/paluu kaksikaistaisella tiellä → ohjaus liukuu sisään ja ulos pehmeästi; ei äkillistä
   rattinykäisyä eikä nopeaa vasen–oikea–vasen-linjanvaihtoa sekunnin parin sisällä.
2. Ohitus alkaa läheltä nopeasti lähestyttävän auton takaa ja vastaantuleva ilmestyy pian → auto joko viimeistelee ohituksen
   tai pudottautuu ohitettavan taakse ajoissa; se ei koskaan jarruta pysähdyksiin tai ryömi vastaantulevien kaistalla.
3. Samassa tilanteessa paluun aikana → auto ohjaa suoraan omalle kaistalle, ei kaarra kohti tien ulkoreunaa.
4. 0.4.38:n kohdat 1–2 (ei polkimien pumppausta hitaan takana, ei pysähdystä vastaantulevien kaistalle) → ennallaan.
Lokitarkistus synkan + ajon jälkeen: scratchpad/diag_lanechg/cl.py (lane_entry/pass_out mediaani ≤ 3.5 m/s², ei yli 6),
polkimien vaihdot; header mod_version = 0.4.39.

## Tarkka jatkokohta
KYSYMYS asiakkaalle: synkataanko 0.4.39 PC:lle (asiakas ajaa itse, auto mode estää sync_mod.sh:n) ja pushataanko
0.4.30–0.4.39 (+ dev-release kuten 0.4.28/0.4.29)? Vastauksen jälkeen: push/release jos lupa; muuten jonosta seuraava
(q164d Codex jätetyt tai q165c, jos asiakkaan ajodataa tulee).

## Jono (järjestys)
q164d Codex jätetyt: P2 sivutieltä liittyjä paluussa, P2 ohitettavan kiihdytys passAheadFitsissä, P3 dv takaakseliin.
Ikäportin pad ei huomioi omaa jarrutusta päätöksen aikana (AGE-havainto). q103 jätetyt (datamoden jako), teleportin/
AI-päällekytkennän lane_entry (170757 ge_t 1036). q165c pysäköity: pass_out kulkee evaderin kautta → aimBlendBlocked estää
kaarevuusrajan; avaus rikkoi 3 rohkeaa ohitustestiä (haara q165c 21b71a54, docs/briefs/q165c_brief.md), odottaa ajodataa.
q156o jäi: s0 11 / ttc 2.3 (tB > tMB) kolaroi kuten ennen.

## Avoimet kysymykset asiakkaalle
- PC-synkka 0.4.39 (aja itse tai salli) · Push 0.4.30–0.4.39? · Syvätutkimus 13.12.: (2) Thompson/UCB myöhemmin; (4) BeamNGpy ei nyt.

## Tiedä tämä nyt
- Codex KELTAINEN (viikko ~47 %, nollaus 19.12.). Apuagentit vain Sonnetilla.
- Worktree-agentit: briiffiin `git worktree add -B <haara> <polku> <main sha>`; briiffit absoluuttisella polulla.
- Testit vain tools/run_lua_tests.sh, oma TMPDIR, -t 3000 -j 4. Ei pkill -f. vown.lua: 200 local / 60 upvalue -raja.
- stoppedCar-skenaarion 85 m on kapeassa ikkunassa (80–90 m): jos se kaatuu, kyse on ajoituksesta, ei välttämättä bugista.
- Lokin header mod_version tulee GE-puolelta: vanha versio = peliä ei käynnistetty uudelleen synkan jälkeen.
- PC-synkka: auto mode -luokitin estää sync_mod.sh:n (s40, s44) → älä kierrä, pyydä asiakasta.
- Push-käytäntö (0.4.28/0.4.29): snapshot-commit + dev-tag + pre-release zipillä, merkintä "untested dev build".
