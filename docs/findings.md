# Vaihe 0 – selvitykset

Selvitysmodi (mod 0.1.0) testaa pelissä, mitkä rajapinnat toimivat, ja kirjoittaa
tulokset tiedostoon. Se **ei aja autoa** (paitsi erillinen ohjaustesti, jonka
käynnistät itse). Tekninen kuvaus: [probe-spec.md](probe-spec.md).

## Näin ajat selvityksen

### Kerran: valmistelut

1. **Linux-pelikone: SSH päälle** (päätteessä): `sudo systemctl enable --now sshd`.
   Katso PC:n osoite: `ip -4 addr` (esim. `192.168.1.30`).
2. **Pelin käyttäjäkansio PC:llä** (se, jossa on `mods/`):
   `find ~ -maxdepth 10 -type d -name mods -path '*BeamNG*' 2>/dev/null`
3. **Kehityskone, repon juuressa:** `cp tools/local.env.example tools/local.env` ja täytä
   PC:n osoite, käyttäjänimi ja polut.
4. **Macin palomuuri:** kun aivot käynnistyvät ensimmäisen kerran, macOS voi kysyä
   saako Python ottaa vastaan yhteyksiä → Salli. Vastaa kysymykseen **ennen** pelin
   ajoa: niin kauan kuin se on auki, pelin viestit eivät pääse aivoille (1. ajossa
   21.11. ne tulivat perille vasta ajon jälkeen).

### Joka kerta

1. **Mac:** käynnistä aivot repon juuressa: `python3 -m brain`
   → tulostaa Macin IP-osoitteen (esim. `192.168.1.20`).
2. **Mac:** vie modi PC:lle: `tools/sync_mod.sh`
3. *(Valinnainen verkkotesti ennen peliä)* Kopioi `tools/fake_game.py` PC:lle ja
   aja siellä `python3 fake_game.py --host 192.168.1.20` → näyttää viiveen ja
   pakettihäviön ilman peliä.
4. **PC:** käynnistä BeamNG.drive, varmista että modi *rajalla* on päällä
   (Mods-valikko), aloita Freeroam esim. West Coast USA:ssa.
5. **Aseta GPS-määränpää** isolla kartalla (M) – reitin lukeminen on yksi testeistä.
6. Pysähdy ja avaa Lua-konsoli. US-näppäimistöllä näppäin on `~`; suomalaisella kokeile
   Escin alla olevaa, 1:n vasemmalla puolella olevaa näppäintä (`§`). Jos konsoli ei aukea,
   näppäin löytyy kohdasta Options → Controls → Bindings → General Debug →
   *Toggle System Console*. Konsolin kontekstivalikossa pitää olla **GE - Lua**
   (oletus; ajoneuvokontekstia tarvitaan vain hätäpysäytykseen). Kirjoita:
   `rajalla_probe.run("192.168.1.20")` (Macin osoite **numeroina** – pelin
   verkkorajaus hyväksyy vain lähiverkon IP-osoitteet, ei nimiä kuten `devbox.local`).
   Jos komento on tuntematon: `extensions.load("rajalla_probe")` ja uudelleen.
7. Kun ruutuun tulee *"drive now"*, aja 8 sekuntia: käännä, kaasuta, jarruta.
8. Noin 20 s kuluttua konsoliin tulee rivi *"Rajalla probe done: net=… veh=…"*.
   Onnistuneessa ajossa `net=ok` ja `veh=ok`, ja aivot tulostavat yhteenvedon Macilla.
   `net=no_reply` = aivot eivät vastanneet ajoissa (palomuuri, väärä IP, aivot eivät käynnissä).
   `veh=error` = ajoneuvopuolen selvitys ei käynnistynyt (virhe näkyy findings-tiedostossa).
9. **Ohjaustesti** (valinnainen, avoimella alueella, auto paikallaan):
   `rajalla_probe.controlTest()` – auto kaasuttaa kevyesti ja kääntää ~6 s, sitten
   jarruttaa. Mikä tahansa oma ohjausliikkeesi keskeyttää testin.
10. **Mac:** hae tulokset: `tools/fetch_logs.sh` → `data/pc/probe/`.
11. Sama uudelleen **BeamNG.Earthissa** (vaiheet 4–8 Earthin kartalla ja GPS-reitillä).

Kun pääset PC:lle, hae samalla pelin Lua-lähdekoodi Macille: `tools/fetch_game_lua.sh`
(menee gitin ohittamaan kansioon `reference/`).

## Avoimet kysymykset

| # | Kysymys | Tulos | Lähde |
|---|---|---|---|
| 1 | LuaSocket (UDP) GE- ja ajoneuvo-Luassa? | **Toimii molemmissa** (`require('socket')`). Verkko kulkee GE:n kautta. | ajo 3 |
| 2 | Earthin GPS-reitin luku | Vakiokartalla toimii (Utah: 105–111 pistettä, `dist_to_goal`). Earth testaamatta. | ajot 1–3 |
| 3 | Tiegraafin kentät Earthissa (leveys, kaistat, nopeusrajoitus) | Vakiokartalla kentät löytyvät (Utah: 3 502 solmua). Earth testaamatta. | ajo 1 |
| 4 | Pelaajan syötteen tunnistus AI-tilassa | `input.event`-kääre näkee peliohjaimen/ratin. Näppäimistön ohjaus (`kbdSteer`) ja yksiakselinen padi ohittavat sen, mutta näkyvät `input.lastInputs["local"]`:ssa. Ohjaustestissä levossa oleva PS4-ohjain ei laukaissut väärää hälytystä (4,6 s). AI-tilassa testaamatta. | ajot 3–4 + pelin lähde |
| 5 | GE ↔ ajoneuvo-Lua: viive ja taajuus | Peli pyöri **~24 fps** (pelkkä 780M-iGPU). GE→auto→GE ~78 ms (2 ruutua), auton data 24 Hz, aivojen RTT ~40 ms (1 ruutu). | ajot 2–3 |
| 6 | Antaako pelin AI suunnittelemansa polun? | Avoin. AI-rajapinnassa on mm. `setPath`, `driveUsingPath`, `getState`, `dumpCurrentRoute`. | ajo 3 |
| 7 | Toimivatko omat ohjaussyötteet? | **Toimivat.** Suodattimella 2 (`DIRECT`) kaasu, ohjaus ja jarru seuraavat 1 ruudussa (~41 ms). Suodattimella 1 (padi) kaasu seuraa 1 ruudussa, ohjaus pehmenee ~0,28 s. Vapautus palautti kaikki syötteet nollaan, siivous ok. | ajo 4 |
| 8 | Lisenssiehdot (Earth, BeamNG-modit), jos julkaistaan | Avoin. | – |

## Tulokset

### 2026-11-21 · Utah · bx (200bx_type_l_M) · peli 0.40.6.0.312033 · Linux

| Ajo | Tiedosto | Tulos |
|---|---|---|
| 1 | `findings_20261121_213817.json` | GE-puoli ok. Auton puoli kaatui (`init`-nimitörmäys, korjattu `8d469ee`). Viestit saapuivat aivoille vasta ajon jälkeen (macOS-palomuurin kysely). |
| 2 | `findings_20261121_215155.json` | Kaikki vaiheet ok, ei virheitä. Kaasu ja ohjaus näkyivät, jarrua ei painettu. |
| 3 | `findings_20261121_215516.json` | Kaikki vaiheet ok. Ohjaus 181, kaasu 200 ja jarru 53 tapahtumaa. Laite oli **PS4-ohjain**: ohjaus tatilla tuli suodattimella 0 ja 6 argumentilla (akselitoiminto `steering`), kaasu ja jarru liipaisimilla suodattimella 1. |
| 4 | `control_20261121_221905.json` | Ohjaustesti `control=ok`, `cleanup=ok`. Nopeus 0 → 2,4 m/s (suodatin 2) → 4,3 m/s (suodatin 1), jarru 1,0 pysäytti 1,5 s:ssa 0,13 m/s:iin. Vapautus: `released_ok` molemmilla, `DIRECT` viimeisenä, suoria `input.state`-kirjoituksia 0, asettuminen 0,084 s (2 ruutua), pelaajan syötteitä ei jätetty voimaan. |

**Havaintoja v0.2:ta varten**
- **Kuvataajuus ~24 fps** (auton `updateGFX`: dt 0,041 s, `sim_over_real` 1,0). Ohjaussilmukka voi siis toimia enintään ~24 Hz, ja jokainen GE:n ja auton välinen kierros vie ruudun (~41 ms). Syy: ajot tehtiin pelkällä integroidulla 780M-näytönohjaimella, koska erillinen RX 7900 GRE ei ollut kytkettynä. Normaalisti kuvataajuus on selvästi korkeampi, mutta v0.2:n täytyy silti toimia myös ~24 fps:llä.
- **`sensors.gx/gy/gz` ovat yksikössä m/s², ja painovoima on mukana:** levossa `gz` ≈ −9,80.
- **Pelin AI käyttää syötteitä** `input.event(x, v, "FILTER_AI", nil, nil, nil, "ai")` (`lua/vehicle/ai.lua:437`). Ohjaus pehmennetään nopeudella 4·rateMult, kaasu ja jarru menevät sellaisinaan.
- **Syötteen lähde (7. argumentti):** peli tallentaa viimeisen arvon lähteittäin `input.lastInputs[source]`:iin. Pelaajan lähde on `"local"`, AI:n `"ai"`. `input.setAllowedInputSource(itype, source, enabled)` voi rajata, mistä lähteistä syötteet hyväksytään.
- **Pelaajan pääasiallinen ohjain on PS4-ohjain.** Ohituksen tunnistuksen täytyy sietää tatin ja liipaisimien kohinaa ja keskikohdan ryömintää (raja nyt |arvo| > 0,05). Raja tarkistetaan ohjaustestin ja v0.2:n datasta.
- **Pelin oma pysäköintijarrun vapautus** kutsuu `input.event('parkingbrake', 0, 2)`. Se ei ole pelaajan syöte.
- **Oma ohjaus suodattimella 2 (`DIRECT`) ei pehmennä lainkaan:** arvo näkyy `electrics`issä seuraavassa ruudussa. Suodatin 1 pehmentää ohjauksen (~7 ruutua 0 → 0,2, pieni ylitys 0,205). Jos v0.2 käyttää `DIRECT`iä, aivojen täytyy pehmentää ohjaus itse.
- **`electrics.steering` on ratin kulma asteina, ja sen etumerkki on päinvastainen** kuin `steering_input`illä (bx: −550° per yksikkö). Ohjauksen seurantaan käytetään `steering_input`ia.
- **Näppäimistösuodattimen (0) ohjaus ei keskity paikallaan:** `input.lua` keskittää vain liikkeessä (`lowSpeedCoef`). Testin alussa pelaajan arvo oli 0, mutta pehmentimen tila oli yhä 0,485, joten pyörät olivat kääntyneinä. Siksi suodattimen 2 ohjaukselle kirjautui `followed=false`, vaikka arvo hyppäsi heti tarkalleen 0,2:een (lähtötaso ei ollut neutraali). v0.2:ssa luovutus pelaajalle: pehmentimen vanha tila voi aiheuttaa ohjausnykäyksen, kun pelaaja tarttuu ohjaimeen (oletus, tarkistetaan).
- **Diagnostiikkavirhe:** yksi ohjaustestin näyte sai edellisen ajon GE-ruutunumeron (saapumisviive −516). Korjattu: uusi ajo nollaa ruutunumeron.
- **Ping:** pelin JSON pyöristää epoch-ajat 0,1 ms:iin, joten `t0`:n kaiku verrataan toleranssilla (korjattu `5da8e99`).

