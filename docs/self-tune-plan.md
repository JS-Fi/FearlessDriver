# Itsesäätyvät kynnykset (L2c) — suunnitelma

Päivitetty: 2026-12-04 · tila: luonnos 2 (Opus-kritiikki 4.12. käsitelty, §9 korvaa ristiriitaiset kohdat §3–§6:sta)

## 1. Tavoite
Asiakas 4.12.: "jos saisimme hybridinä neuroverkkoa sääntöjen kanssa, että kaikki ajosuoritusta parantava oppi
osattaisiin säätää lopulta itse, niin olisi aika kova" (learning-plan §10.6). Ensimmäinen askel on yleinen
mekanismi, jolla merkityt kynnykset (`-- learnable (L2b)`) säätyvät itse ajon lopputuloksista, ilman
käsihyväksyntää, koodiin kirjatun turvavälin sisällä. Pito-oppi (`fearless/grip`) on malli: raja nousee
onnistumisesta pienin askelin ja laskee epäonnistumisesta heti isommin.

Ensimmäiset kohteet (0.4.12): kohtaamiset ja odotusajat, koska niille on jo näytteet (0.4.10) ja asiakkaan
käsidata (4.12. varjoloki: 41 puhdasta kohtaamista, kylkiväli med ~0,8 m, p10 ~0,2 m, v_min med 27 m/s).
Ohitukset (L2: näkymäaika, vastaantulijan varaus) kytketään samaan mekanismiin seuraavaksi.

## 2. Periaatteet
1. **Turvaväli koodissa.** Jokaisella kynnyksellä on `min`, `max` ja oletus; säätö ei koskaan mene välin
   ulkopuolelle. Turvakerrokset (ajoneuvovahti, kolarivahti, sokea mutka, harja, pysähtymismatka,
   vastaantulijan varaus) eivät ole säädettäviä.
2. **Huono painaa enemmän kuin hyvä.** Rohkeampaan päin pieni askel vasta usean peräkkäisen onnistumisen
   jälkeen; varovaisempaan heti isompi askel. Kosketus: iso askel + rohkeampaan päin tauko N näytettä.
3. **Vain aidot näytteet.** Näyte lasketaan vain, kun tilanne on kynnyksen kannalta merkitsevä (esim.
   kohtaaminen, jossa kylkiväli oikeasti rajasi). Epäselvä lopputulos (ajo keskeytyi, pelaajan ohjaus) ei
   säädä mitään.
4. **Läpinäkyvä.** Jokainen muutos lokiin (`tune`: nimi, vanha, uusi, syy, näytteiden määrä) ja valikkoon
   nollaus ("forget tuning"). Pisteraportti näyttää säädetyt arvot ajoittain.
5. **Asiakkaan käsiajo opettajana.** Varjolokin puhtaat käsikohtaamiset antavat alarajan lähtökohdan:
   välin `min` ei mene asiakkaan p10:tä tiukemmaksi (vrt. ohitusmarginaalit asiakkaan ajoista, 29.11.).

## 3. Rakenne
- **`fearless/tune`** (uusi, puhdas moduuli, `common/fearless/tune.lua`; ei peli-API:a, toimii testeissä):
  - rekisteri `M.PARAMS[name] = {default, min, max, up, down, n_up, hold, scope}`
    (`up`/`down` askelkoko, `n_up` onnistumisia ennen rohkeampaa askelta, `hold` kosketuksen jälkeinen tauko,
    `scope` = `"driver"` tai `"surface"`);
  - tila `state[name][key] = {v, ok, bad, hold, n}` (`key` = pintaluokka `asphalt`/`loose` tai `"*"`);
  - `M.value(state, name, key)` → säädetty arvo (oletus, jos ei tilaa);
  - `M.record(state, name, key, outcome)` → `outcome` ∈ `bolder_ok` (onnistui marginaalilla, rohkeampi olisi
    riittänyt), `ok` (onnistui niukasti: ei muutosta), `worse` (turha hidastus/pysähdys = liian varovainen,
    laskee rohkeampaan päin heti yhden askeleen), `bad` (läheltä piti / keskeytys: varovaisempaan),
    `contact` (kosketus: iso askel varovaisempaan + `hold`); palauttaa muutoksen tai nil;
  - `M.clean(t)` validoi ladatun tilan (tuntematon nimi pois, arvo väliin, ei-äärellinen pois);
  - `M.dump(state)` / literal tallennusta varten.
- **Laajuus: kuljettaja, ei auto.** Kohtaamisväli ja odotusajat ovat ajotyyliä, eivät auton fysiikkaa, ja
  auton profiili vaihtuu jokaisesta osa- tai rengaspainemuutoksesta. Siksi tila tallennetaan yhteen
  kuljettajatiedostoon GE:ssä (`fearless/tune.json`, sama malli kuin `fearless/profiles`), ladataan ajon
  alussa käynnistyskomennossa ja palautetaan ajon lopussa (kuten profiili). Auton leveys on jo
  laskennassa mukana; autokohtainen siirtymä (learning-plan §5) myöhemmin, jos data sitä vaatii.
- **Ajon aikana** säätö vaikuttaa heti (sama ajo oppii), ja tila tallentuu ajon lopussa.

## 4. Ensimmäiset kynnykset (0.4.12)
| Kynnys | Nyt | Väli | Onnistuminen (rohkeampaan) | Epäonnistuminen (varovaisempaan) |
|---|---|---|---|---|
| `STAND_WAIT_S` (seisovan jonon ohitus) | 3,0 s | 1,0–6,0 s | `stand_sample` ohi puhtaasti, jono pysyi paikallaan | jono lähti liikkeelle ohituksen aikana / keskeytys / kosketus |
| `STANDOFF_S` (nokikkain-purku) | 2,0 s | 0,8–5,0 s | purku omalla ohituksella ilman kosketusta | kosketus / peruutus tarvittiin |
| Kohtaamisen sivuvara (kapea-pysähdyksen `need`-marginaali ja kohtaamisen kaistaraja; tarkka kytkentä selvitetään toteutuksessa) | nykyinen | alaraja asiakkaan p10:stä | `meet_sample` ohi vauhdissa, `gap_min` ≥ vara + 0,3 m, ei kosketusta | kosketus / `gap_min` < 0,1 m |
| Kohtaamisen hidastus (`worse`) | — | — | `meet_sample` decision stop/slow, mutta `gap_min` jäi reilusti yli tarpeen (turha hidastus) → yksi askel rohkeampaan heti | — |
| `TURN_HOLD_MAX_S` | 8 s | 3–15 s | (seurataan, säätö vasta datan jälkeen) | — |

Askelkoot ja `n_up`: aloitusarvot `up` = 5 % välistä, `n_up` = 3, `down` = 3 × `up`, `hold` = 5 näytettä
(itsekin `-- learnable` myöhemmin).

## 5. Työnjako
1. Suunnitelma (seniori) + Codex-kritiikki (`--effort high`).
2. `fearless/tune` + yksikkötestit + profiilin tapaan GE-tallennus (`fearless/profiles`-malli) ja
   valikon nollaus: **Sonnet High** (rajattu, ei ajologiikkaa).
3. Kytkentä ajoon (`vown.lua`: arvojen luku päätöskohdissa, näytteiden lopputulos → `M.record`, `tune`-loki):
   **Opus**.
4. Katselmointi (Codex tai Opus), koko sarja, README 0.4.12, hyväksymistesti.

## 6. Definition of Done
- `fearless/tune` testattu: rajat pitävät, epäsymmetria, `hold`, `clean` hylkää rikkinäisen tilan,
  dump → clean → sama tila.
- Tila säilyy ajojen ja Ctrl+R:n yli (GE-tiedosto); "forget tuning" nollaa.
- Ajoneuvotesti: toistuvat puhtaat kohtaamiset laskevat varaa kohti alarajaa; kosketus nostaa heti;
  turha pysähdys kohtaamisessa siirtää rohkeampaan; ajo ei koskaan lue arvoa välin ulkopuolelta.
- Loki `tune` jokaisesta muutoksesta; pisteraportti näyttää nykyiset arvot.

## 7. Hyväksymistesti (pelissä)
Aja kapeilla teillä liikenteen kanssa 15–20 min. **Odotettu:** lokissa `tune`-muutoksia; kohtaamisten
hidastukset harvenevat ajon edetessä; jos auto kolhaisee vastaantulijaa, vara kasvaa heti (loki). Ctrl+R ja
uusi ajo jatkavat säädetyistä arvoista; "forget tuning" palauttaa oletukset.

## 8. Riskit
- **Väärä lopputulosluokka** → säätö väärään suuntaan. Torjunta: vain merkitsevät näytteet, epäselvä ei säädä,
  epäsymmetria.
- **Ajelehtiminen yhden huonon päivän mukaan.** Torjunta: välin rajat, `hold`, nollaus valikosta.
- **Kytkentä vaikuttaa muihin päätöksiin** (sama marginaali käytössä monessa paikassa). Torjunta: säädetty
  arvo vain nimettyyn päätöskohtaan, ei globaaliin vakioon.

## 9. Opus-kritiikki 4.12. ja päätökset (korvaa ristiriitaiset kohdat yllä)
Kritiikin tuomio: "go with changes". Seniorin päätökset:
1. **Säädä vain sitä, mikä oikeasti rajasi** (kriittinen). Kohtaamisen hidastuksen voi asettaa moni raja
   (`VEH.meetCapV` / `laneCapsStep`, `narrowMeet` 12 m/s kun vastaantulija ei pidä kaistaansa, `veh_guard`,
   mutkat). Ensin `meet_sample`iin kenttä `bind` (mikä raja asetti v_min:n), `holds` ja voimassa olleet
   säätöarvot; `M.record` kutsutaan vain, kun säädettävä kynnys oli sitova. Ennen kytkentää 4.12. loki
   ajetaan offline-toistona läpi.
2. **"worse" (turha hidastus) vain, kun `bind` on säädettävä kynnys**, sama `n_up` kuin onnistumisilla.
   Säännöillä versionumero (kuten profiilin `lat_v`), jotta väärä sääntö voidaan pyyhkiä.
3. **Mittaus:** kylkiväli `EV.quadGap`illa auton kiertymä huomioiden (kuten `standMeasure`); kosketus
   vaurion noususta (`VEH.damageNow()`), ei geometriasta; lisäksi lokiin oma etäisyys keskiviivaan ja
   vastaantulijan sivusiirtymä (vastaantulijan väistö ei ole oma ansio).
4. **`STANDOFF_S` jaetaan:** `STANDOFF_S` (purkupäätös, säädettävä) ja `GUARD_STAND_S` (vahdin
   vapautus, kiinteä). Turvakerros ei säädy.
5. **Kohtaamisen päivityssääntö:** porrassäännön sijaan AI:n puhtaiden kohtaamisten kylkivälin kvantiilit
   ohjataan kohti asiakkaan käsidataa (med ~0,8 m, p10 ~0,2 m): pieni, rajattu siirto per kohtaaminen
   suhteessa eroon. Vaurio = epäsymmetrinen veto (iso varovainen askel + tauko).
6. **`STAND_WAIT_S`:** lokiin jokaisen jonon seisonta-aika liikkeelle lähtöön asti (myös katkaistut);
   odotus jakaumasta (P(jono lähtee tyypillisen ohituksen aikana) < X). Odotusajat saavat mennä ajoon heti.
7. **Tila GE:ssä:** näytteet tulevat jo GE:hen; GE ajaa `M.record`in, kirjoittaa `fearless/tune.json`in ja
   työntää uudet arvot autoon. Auto ei säilytä säätötilaa (unohdus, loki ja Ctrl+R ilman profiilin
   ongelmia). Avain aluksi vain `"*"`; pintaluokka (`rcl`) myöhemmin, kun dataa riittää.
8. **Lukitus manööverin ajaksi:** arvo lukitaan kohtaamisen/jonon/purun alussa, päivitys vain kun mitään
   ei ole auki. Arvot välitetään tyylitaulun kopiona (`fearless/style`: moduulit saavat tyylin parametrina).
9. **Varjo ensin kohtaamiselle:** yksi pelisessio niin, että säädetty arvo lokitetaan nykyisen rinnalle;
   odotusajat suoraan ajoon.
10. **Kohtaamisen nuppi:** kohtaamisen nopeuskatto-käyrä (`style.meetFreeGap`, `meetFastV` kohti
    ~35 m/s), luetaan vain `VEH.meetCapV`issä ja `laneCapsStep`issä. `narrowSpare`a ei säädetä (syöttää
    pysähdyspäätöksiä). `narrowMeet`-varakatto (vastaantulija ei pidä kaistaa) on erillinen, nimetty päätös.
11. **DoD lisäys:** offline-toisto olemassa olevista AI- ja käsilokeista puhtaan moduulin läpi (arvojen
    kehitys, muutosten määrä); jokainen näyte kantaa voimassa olevan arvon; hyväksymistesti vertaa AI:n
    v_min- ja välijakaumaa asiakkaan jakaumaan.

**Uusi järjestys:** (a) `meet_sample`/`stand_sample`-kentät (`bind`, quadGap, vaurio, seisonta-ajat) +
`STANDOFF_S`-jako — Opus; (b) `fearless/tune` (kvantiiliseuranta + porras + veto) + GE-omistus +
offline-toisto — Sonnet High; (c) kytkentä tyylikopion kautta, odotusajat ajoon, kohtaaminen varjoon — Opus;
(d) katselmointi (Codex extratehtävänä, asiakas 4.12.).
