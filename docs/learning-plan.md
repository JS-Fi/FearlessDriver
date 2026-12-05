# Oppimissuunnitelma: sääntöpohja + opitut säädöt (hybridi)

Päivitetty 2026-12-04 (Codex-kritiikki 1 kierros käsitelty §11: 1 kriittinen, 3 vakavaa, 2 pientä).
Tausta: README §7.3 (alkuperäinen vaihe C: hallinnan menetyksen ennustin + residual-RL), PROGRESS →
Päätökset 2026-11-23 "ei neuroverkkoja eikä syvää vahvistusoppimista" — **asiakas avasi linjauksen
uudelleen 4.12.** (§1). Nykyinen oppiminen: pito (`fearless/grip`), pysähtymiskyky (`stopCap`),
lähtövaihde (`fearless/gear`), kiihtyvyyskäyrä ajon aikana (`fearless/power`), ohitusmarginaalit
asiakkaan puhtaista ohituksista (erä N, varjotyökalu `brain.acceptance.overtakes`).

## 1. Tavoite ja asiakkaan sanat (4.12.)
- "olisiko se kuitenkin meilläkin tässä se juttu - kenties jonkunlaisena hybridinä? Sääntöpohjaisuutta
  ja sitten vaikka juuri etäisyyksien, varoaikojen, nopeuksien jne säätöä pienen neuroverkon
  oppimisen pohjalta? Esim: Puhtaat ohitukset ja auton pysyminen ehjänä palkitsevat ja sitten auton
  vahingoittuminen tai paikallaan oleminen rankaisee?"
- "muiden autojen kovasta jarrutuksesta ei tarvitse välittää" (ei rangaistusta, §4).
- Vaihtuvat autot, "niiden erilainen luonne ja teho" (§5).
- Ilman liikennettä: "oppia ajamaan reitit mahdollisimman nopeasti ja optimoiden ajolinjoja ja vauhtia
  oppimansa perusteella" (§3 L4–L5).
- "jos saatu tien leveys on kapeampi, kuin mitä tie on oikeasti, niin voidaan käyttää sitä
  tosiasiallista tien leveyttä hyväksi" · risteyksen 90° käännös: "aloittaa hyvissä ajoin eli ikään
  kuin leikata sisäkautta […] tämä epäonnistuisi käytännössä, jos törmättäisiin kanttikiveen tai
  tolppaan" (§3 L3).
- Asiakas hyväksyi järjestyksen (pisteytys ensin) ja autokohtaisuuden mallin; "Kyllä, suunnitelma".
- Voimassa olevat linjaukset: rohkea kaikkialle, kolarit sallitaan, marginaalit asiakkaan puhtaista
  suorituksista (29.11.); jokainen kokoonpano on oma autonsa (22.11.); ei fysiikkaoikoteitä.

## 2. Periaatteet
1. **Säännöt ovat suojakerros, oppiminen säätää rajoja.** Fysiikka ja ehdottomat rajat (sokea mutka,
   harja, pysähtymismatka, `stopCap` ei koskaan nouse oppimalla, luisto leikkaa heti) pysyvät
   koodina. Opittu osa liikkuu vain sääntöjen sallimalla alueella.
2. **Data ennen mallia.** Ensin mitataan ja pisteytetään (L1), sitten säädetään muutamaa parametria
   (L2), neuroverkko vasta kun dataa on satoja–tuhansia näytteitä. Yksinkertaisin riittävä malli
   voittaa: kynnys → logistinen regressio → pieni MLP.
3. **Varjotila ennen käyttöä.** Jokainen opittu ennustin lokittaa ensin ennusteen ja toteuman
   ajamatta autoa; ajoon vasta kun varjodata osoittaa sen nykyistä paremmaksi.
4. **Autoneutraalit syötteet** (§5): malli näkee aikoja ja metrejä, jotka on laskettu auton omilla
   mitatuilla kyvyillä, ei auton nimeä.
5. **Huono voittaa hyvän.** Kerran epäonnistunut paikka (reuna, kulma) pysyy huonona; yksi
   epäonnistuminen painaa enemmän kuin yksi onnistuminen (kuten `fearless/grip` `LOSS_CUT`).
6. **Koulutus Macilla, ajo Luassa.** Python koulii (`brain/`), painot viedään Lua-taulukkona
   profiiliin tai datatiedostoon; pieni MLP lasketaan Luassa mikrosekunneissa. Modi ei saa uusia
   riippuvuuksia. Pythonin stdlib-linjaus (21.11.) pätee L1–L3:een; numpy otetaan vasta kun
   koulutus sitä vaatii (L6/L4b), PyTorch vain jos numpy ei riitä.

7. **Jokainen tilanne on näyte, ei uusi sääntö** (asiakas 4.12.: "opitaan nyt kaikista mahdollisista
   tilanteista, myös kohtaamisista"). Kun pelitesti paljastaa huonon päätöksen (turha pysähdys,
   nokikkain, liian varovainen käännös), korjaus tekee tilanteesta myös lokitetun ja pisteytetyn näytteen
   (piirteet + päätös + lopputulos), ja säädetty kynnys merkitään opittavaksi. Turvarajat (vahti,
   kolarisuoja, sokea mutka, harja, pysähtymismatka) pysyvät koodina.

## 3. Vaiheet
Järjestys = toteutusjärjestys. Jokainen vaihe on oma eränsä (oma Codex-katselmointi, hyväksymistesti).

### L1 — Ajon pisteytys + kiihtyvyyskäyrän tallennus
- **Raakamittarit ensin, painotettu pistemäärä vasta niiden jälkeen** (Codex #2). `python3 -m
  brain.acceptance.score <lokit>` laskee jokaisesta omasta ajosta §4:n signaalit; tulosrivi per ajo:
  päivä, auto (profiilin avain), kartta, alusta-osuudet, km, aika, signaalit. Lokikentät vaihtelevat
  versioittain → puuttuva signaali on **tuntematon**, ei nolla. Painotettu pistemäärä kytketään, kun
  raakamittareita on verrattu samalla autolla ja reitillä.
  - Lasketaan nykyisistä lokeista: vaurio (`damage`-sarja), keskeytys (`pass` phase `abort`), paluu
    liidin taakse (`back`, oma laskuri), jumi nopeudesta ja paikasta (tahallinen odotus pois;
    `no_exit` voi olla hylkäys ennen ohitusta), aika hitaamman takana `veh_id` / `veh_gap` /
    `veh_vl`:stä (`veh_vl` lisätään `log.py`:n `PLAN_KEYS`iin; "hitaampi" = alle vapaan tavoitenopeuden).
  - **Uusi lokitus** (modiin, pieni): kaistarajan ylitys ja paluu (auton kori, ei keskipiste) sekä
    paluuhetken lähin vastaantulija (etäisyys, sulkeutumisnopeus, aikaväli). `tr_car` on 1 s:n
    karkea, `done.gap` on ohitetun auton väli ja varjon `slack` on ennuste — ne eivät riitä.
- **Kiihtyvyyskäyrä profiiliin:** `fearless/power`in lokerot tallentuvat profiiliin valinnaisena,
  validoituna kenttänä (vanha profiili luetaan ennallaan) ja ladataan ajon alussa. Nyt käyrä elää
  vain auton Lua-istunnossa (`VEH.powerEnv`, Codex vahvisti) ja nollautuu auton uudelleenlatauksessa,
  jolloin heikon auton ensimmäiset ohitukset arvioidaan pidosta (yliarvio). Lokeron persentiili
  lasketaan sen näytehistoriasta → historia (viimeiset `KEEP`) tallennetaan, ei pelkkää arvoa.
- DoD: raakamittarit kaikille `data/pc/logs`in omille ajoille ilman kaatumista, tuntematon merkitty;
  jokaisella signaalilla yksikkötesti synteettisellä lokilla; käyrä säilyy auton uudelleenlatauksen
  yli (Lua-testi tallennus → lataus → `at(v)` sama **ja uusi näyte latauksen jälkeen päivittää
  lokeron kuten ilman latausta**); vanha profiili ilman käyrää toimii kuten nyt.
- Hyväksymistesti: asiakas ajaa samalla autolla kaksi ajoa, Ctrl+R välissä; toisen ajon ensimmäinen
  ohitus käyttää mitattua käyrää (loki), pisteraportti listaa molemmat ajot.

### L2 — Ohitusparametrien säätö merkityistä tilanteista
- Jokainen ohitustilanne (AI:n oma yritys, AI:n hylkäämä tilaisuus, asiakkaan käsiohitus) on
  merkitty näyte: piirteet päätöshetkellä (§5) + lopputulos (puhdas / keskeytys / läheltä piti /
  kolari) + pisteiden osuus.
- Parametrit (3–6): rohkeussäännön näkymäaika ~1,6 s, kilpapito-osuudet 0,8 / 0,7, paluun
  marginaali, keskeytyskynnys.
- **Historia vain seuloo, peli arvioi** (Codex #3): hylätyllä ohituksella ei ole lopputulosta,
  käsiohitus kertoo toisen kuljettajan ajosta, ja esim. kilpapito-osuus muuttaa jo hyväksytynkin
  ohituksen kulun. Siksi offline-vaihe vain **näyttää, mitkä päätökset muuttuisivat** ehdotetulla
  arvolla (montako lisäyritystä, missä tilanteissa) ja hylkää selvästi huonot.
- Arviointi pelissä: **yksi parametri kerrallaan**, toistettavat skenaariot (sama kartta, sama
  liikenne-asetelma) A/B-ajona; mitataan kaikki yritykset, keskeytykset, vauriot ja L1:n
  raakamittarit. Sama rajoite koskee L6:ta: malli tarvitsee pelissä tehtyjä kokeiluja, ei pelkkää
  historiaa.
- DoD: seulontaraportti (muuttuvat päätökset) + A/B-skenaarion tulos; arvo koodiin vain asiakkaan
  hyväksynnällä.

### L2b — Kohtaamiset ja jyrkät käännökset näytteiksi (asiakas 4.12.)
- Kohtaaminen (kapea tie, vastaantulija): piirteet (tien leveys ja todellinen luodattu tila, oma ja
  vastaantulijan leveys, nopeudet, näkyvyys, pinta), päätös (ohi vauhdissa / hidastus / pysähdys /
  väistö pientareelle, sivuväli) ja lopputulos (kosketus, läheltä piti, odotusaika, nokikkain-aika,
  menetetty aika). Pisteytys L1:n hinnoin (jumi 1 s/s, kolari 30 s).
- Opittavat kynnykset ensin: kohtaamisen sivuvälin tarve (nyt `need` 2,43 m), pysähdyspäätös,
  lähtö nokikkain-tilanteesta (kumpi väistää / milloin lähdetään).
- **Asiakkaan käsiajo mallina:** varjoloki kirjaa asiakkaan omat kohtaamiset (nopeus, sivuväli,
  pysähtyikö) → hänen puhtaista kohtaamisistaan välit ja nopeudet (kuten ohitusmarginaalit).
- Jyrkkä käännös (`turn`): todellinen ajettu leveys ja säde (mihin auto mahtui) → opittu tieleveys
  paikalle; epäonnistunut `turn_room` on näyte (ennustettu vs. luodattu tila).
- Varjotila ensin (ennuste rinnalla lokiin), ajoon kun parempi. DoD: `meet`-näytteet lokissa ja
  Python-raportti (`brain.acceptance`), asiakkaan käsikohtaamiset mukana.

### L3 — Todellinen tieleveys ja risteyksen kulmat (ensikertainen tie)
- **Nykytila (Codex #5, korjattu):** `fearless/edge` koettelee jo annetun reunan lisäksi
  `OUTER_REACH` = 1,0 m sen yli (0.4.3 5j-A: tasainen / kanttikivi / huono, vaakasäde ohuelle
  seinälle), mutta tulosta (`outerLaterals`) käyttää vain väistön ja kohtaamisen tila (`cons`), ei
  tavallinen ajolinja. Mutkan kummankin haaran havainnot kysytään jo (`legVerdict`, 0.4.3 5c-B).
  **Ensin ajetaan tämän vaiheen hyväksymisskenaariot nykykoodilla** ja rajataan muutos niihin
  aukkoihin, jotka oikeasti näkyvät.
- **Koettelu ulospäin ajolinjaan:** ulomman koettelun ulottuma kasvaa (enintään `EXT_MAX`) ja sen
  tulos saa leventää `line.bounds`ia. Ehdot (Codex #1, kriittinen):
  - **todiste tien jatkumisesta:** useita peräkkäisiä hyväksyttyjä näytteitä, ei yksittäistä pistettä;
  - **koko korin pyyhkäisemä alue** tarkistetaan (kuten `cons.validate`), ei vain reunapiste;
  - **lukitus vasta kun varmistettu kattavuus riittää jarrutukseen ja paluuseen** levennetyltä
    linjalta; `max(REACH, REACH_T·v)` on tavoite, ja säteiden budjetti voi loppua reunapisteiden
    jälkeen → kattamaton = vanha raja;
  - **fyysinen reuna ja kaistajako ovat eri asioita:** liikenteen ollessa näkyvissä kaistaraja
    pysyy (lanemode, "koko tie jos vapaata"); risteyksen leikkaus ei vie koria vastaantulevalle
    kaistalle kummallakaan haaralla, kun siellä on liikennettä;
  - **väärät "ajettavat" alueet:** tasainen nurmi, katutason jalkakäytävä, parkkialue ja loiva ramppi
    läpäisevät korkeustestin. Selvitetään, palauttaako pelin säde materiaalin (nurmi vs. asfaltti);
    jos ei, levennetyn alueen pito arvioidaan pientareen tapaan (`shoulderStop`, μ ≤ 0,55).
- **Risteyksen sisäkulma:** reitin kääntyessä risteyksessä koetellaan kahden tien välinen sisäkulma
  (ruudukko kulman alueelta, samat ehdot kuin yllä). Ajettava, tasainen kulma → linja saa aloittaa
  käännöksen aiemmin ja ajaa suuremmalla säteellä.
- **Tolpat:** alaspäin säteet eivät näe ohutta tolppaa → vaakasäteet auton korkeudella levennetylle
  alueelle (este-koettelun tapaan neljällä korkeudella). Ohut tolppa voi silti jäädä säteiden väliin:
  hyväksytty riski (rohkea linja), ja osuma merkitsee paikan huonoksi (alla).
- **Epäonnistuminen muistiin:** kosketus / isku jousitukseen / vaurio levennetyllä alueella →
  paikka huonoksi ajon loppuun (L5:ssä pysyvästi). Huono voittaa hyvän.
- **Marginaali puhtaista leikkauksista:** reunamarginaali opitaan siitä, kuinka lähellä kanttikiveä
  puhtaat leikkaukset kulkivat ja mistä alkaen tuli osumia (kuten ohitusmarginaalit erässä N).
- Earthin järjestelmällinen leveysvirhe tietyypeittäin (tilasto) kertoo **mistä kannattaa koetella**,
  ei koskaan anna lupaa ajaa koettelematta.
- Raja: kovassa vauhdissa koettelun ulottuma (`max(REACH, REACH_T·v)`) ei ehdi varmistaa koko mutkaa
  → ensikerralla leveneminen näkyy lähinnä hitaammissa kohdissa; L5 tuo muistin.
- DoD: Lua-testit (leveä todellinen tie annettua kapeammalla → linja levenee; kanttikivi / oja /
  tolppa annetun reunan takana → ei levene; risteys, jonka kulma on ajettava → suurempi säde;
  kulmassa kanttikivi → ei leikkausta); `test_vown_*`-sarjat ennallaan.
- Hyväksymistesti: kaupunkiristeys ja Earthin kapeaksi merkitty tie; AI aloittaa käännöksen
  aiemmin ja käyttää koko asfalttia, ei osu kanttikiveen; loki `edge` näyttää levennetyt kohdat.

### L4 — Mutkanopeuden ennustin (varjotila)
- Jokainen ajettu mutka on näyte: piirteet (kaarevuus edessä, kiristyvä/aukeava, mäki, harja,
  kallistus, alusta, nopeusväli, auton opittu pito ja kiihtyvyys) → toteutunut nopeus ja luisto /
  ei luistoa. Dataa satoja tunnissa.
- **Merkintä (Codex #6):** luistoton mutka kertoo vain, että sen nopeus riitti, ei suurinta
  turvallista nopeutta (alaraja). Ylärajan antavat luistot ja rajanhaku (`probe`-kokeilut). Siksi
  ensin luiston riskin ennuste: varjovertailu nykyinen fysiikkaennuste vs. yksinkertainen
  luistoriskin kynnys; luistojen väheneminen todennetaan vasta ajotestissä.
- L4a: loki `corner` (ennuste nykyisellä fysiikalla, toteuma, luisto) — ei vaikuta ajoon.
- L4b: Macilla pieni malli fysiikkalaskun **korjaukseksi** (residuaali, ei korvaaja): logistinen /
  MLP; validointi ajoittain jaetulla datalla (ei samoja mutkia opetus- ja testijoukossa).
- DoD L4a: `corner`-tapahtumat kaikilla alustoilla, Python lukee ne; L4b: raportti, paljonko malli
  pienentää ennustevirhettä ja luistojen määrää verrattuna fysiikkalaskuun.

### L5 — Reittimuisti (asiakkaan merkitsemät radat ja reitit)
- Vain merkityt radat (asiakas §10.2): Earthin kertareitit opitaan yleisesti (L3, L4, L6).
- Rata tunnistetaan (kartta + polun geometria); muistiin mutkittain jarrutuspiste, mutkanopeus,
  linjan sivupaikka, käytetty pito, sekä L3:n reunat ja kulmat (ok / huono).
- **Mutkakohtainen oppiminen kierros kierrokselta:** marginaalia jäi → seuraavalla kerralla pykälä
  rohkeammin; luisto / reuna → pykälä varovaisemmin. Palkkio kierrosaika, rangaistukset §4.
  Mutkat lähes toisistaan riippumattomia → muutama ajokerta riittää.
- **Haamu:** asiakkaan omat kierrokset tallennetaan; AI vertaa mutkittain ja ottaa linjan ja
  jarrutuspisteen kohdista, joissa asiakas oli nopeampi (opettaja–oppilas).
- **Aikaoptimaalinen linja** Macilla ajojen välissä opitulla automallilla (pito, ellipsi,
  kiihtyvyyskäyrä): heikko auto pyöreämmin, tehokas myöhäinen kääntö ja suora ulostulo. Nyt linja on
  geometrinen minimikaarevuus (`fearless/path`).
- Tuote-UI (kellotus, ennätykset, rata vs. kertareitti) kysytään asiakkaalta ennen L5:tä (§10).

### L6 — Ohituspäätöksen malli + autokohtainen korjaus (kun dataa riittää)
- Kun merkittyjä ohitustilanteita on satoja: malli P(puhdas ohitus | piirteet §5). **Rohkeussäädin =
  kynnys.** Säännöt (sokea mutka, harja, varausverho) pysyvät suojana; malli ei voi sallia sitä,
  minkä sääntö kieltää.
- Autokohtainen korjaus: yhteinen malli + pieni autokohtainen siirtymä, joka alkaa nollasta ja
  kasvaa auton omista lopputuloksista (karkeasti 10–20 ohitusta ennen tuntuvaa vaikutusta).
- Varjotila ensin (ennuste vs. nykyinen sääntö lokiin), ajoon vasta kun parempi.

### L7 — Mutkaennustin ajoon
- L4b:n malli korjaa nopeusprofiilin mutkarajaa, kun varjodata osoittaa sen paremmaksi. Pito-oppi ja
  luiston leikkaus pysyvät (malli ei ohita `fearless/grip`in turvaseurantaa).

### L8 — (valinnainen) Automaattinen yöajo
- Vakiokartalla liikenne + resetointi Lua-modilla (README §7.3.3) → tuhansia tilanteita yössä. Vasta
  tässä syvä vahvistusoppiminen alkaa olla realistinen. Vaatii asiakkaan luvan PC:n käyttöön.

## 4. Pisteytys (palkkio)
Oletuspainot ovat lähtöarvoja; asiakas säätää (§10). Kaikki signaalit lokista, ei uusia antureita
L1:ssä, ellei §11 toisin osoita.

| Signaali | Suunta | Huomio |
|---|---|---|
| Eteneminen reitillä / aika maaliin | + | Pääsignaali. Ei ohitusmäärää palkkioksi (houkuttelee turhiin ohituksiin) |
| Puhdas ohitus | + | |
| Vaurio (telemetrian damage-hyppy), törmäys luokan mukaan | − | Nokkakolari vastaantulijaan > kylkikosketus. Maltillinen paino (rohkea linja) |
| Paikallaan / jumissa (`no_exit`, seisova, ei etene) | − | |
| Läheltä piti: pienin aikaväli vastaantulijaan paluussa | − | Tiheä signaali, kolareita paljon yleisempi |
| Aika hitaamman auton takana | − | Ilman tätä varovaisuus ei maksa mitään |
| Keskeytetty ohitus | − (pieni) | Parempi kuin kolari |
| Aika vastakaistalla | − (pieni) | Riskialtistus |
| Pidon menetys, ulosajo, spin, reunakosketus | − | Osa jo `grip`-tapahtumina |
| ~~Muiden autojen kova jarrutus~~ | — | **Ei käytössä** (asiakas 4.12.) |

Palkkion huijausriskit: liian kova vauriorangaistus → ei ohita; liian heikko seisomisrangaistus →
sama toisesta syystä. Siksi pisteiden rinnalla raportoidaan aina raakaluvut (ohitukset / km,
kolarit / 100 km, aika takana), ja pisteiden muutos tarkistetaan niistä.

Vertailtavuus autojen välillä: absoluuttinen aika ei ole vertailukelpoinen → suhdeluvut (puhtaiden
osuus, marginaalit, kolarit / km, aika takana) ja versiovertailu samalla autolla ja reitillä.

## 5. Autokohtaisuus
| Mikä vaihtelee | Missä |
|---|---|
| Teho, kiihtyvyys | `fearless/power` → profiiliin (L1) |
| Pito, jarrut, ellipsi | Profiili alustoittain (on); ellipsin muoto L4:n piirteenä |
| Luonne (heittävä, työntävä, keinuva) | Autokohtainen korjaus yhteisen mallin päälle (L6), pito-oppi |
| Rohkeus, tyyli | Yhteinen malli + rohkeussäädin |

Ohituspiirteet (autoneutraalit): ennustettu ohitusaika auton käyrällä vs. vapaa aika, paluun varmuus
(s), pysähtymismatka vs. näkyvyys, nopeusero, kaistan leveys, alusta, näkyvyysaika, liidin
kiihtyvyys.

## 6. Data
- Lokit `data/pc/logs` (haku `tools/fetch_logs.sh`), näytteissä `damage`, `plan` (veh_gap, lim, surf,
  dev); tapahtumat `pass`, `passed`, `crash`, `veh_guard`, `grip` (loss/slide), `edge`, `w_pass`
  (varjo). L1 kartoittaa puuttuvat kentät (§11) ja lisää vain välttämättömät.
- Koulutusdata ja painot `data/learn/` (versioitu, ei henkilötietoja).

## 7. Riskit
- **Dataa liian vähän** (ohitukset): L6 portitettu datamäärällä; L2 pienin askelin.
- **Ylisovitus muutamaan autoon / karttaan:** autoneutraalit piirteet, validointi pidetyllä datalla.
- **Earthin striimaus ja liikenteen satunnaisuus** → sama reitti ei toistu täsmälleen: L5 vertaa
  mutkittain, ei kokonaisaikaa yksin.
- **Tolppa säteiden välissä** (L3): hyväksytty, paikka huonoksi.
- **Varjo vs. todellisuus:** malli joka on hyvä lokissa voi olla huono ajossa (päätös muuttaa
  tilanteita) → jokainen ajoon kytkentä pelitestataan.

## 8. Mitä ei tehdä
- Ei ohjauksen / nopeussäätimen korvaamista neuroverkolla (toimii, ja pito-oppi on jo datavetoinen).
- Ei kamerakuvaa, ei pelin ulkopuolisia antureita, ei fysiikkaoikoteitä.
- Ei automaattista parametrimuutosta ajoon ilman asiakkaan hyväksyntää (L2) tai varjotodistetta (L6–L7).
  (Päivitetty 4.12. §10.6: tavoite on itsesäätyvä hybridi; rajattu itsesäätö sallitaan, kun mekanismi on
  hyväksytty — turvaväli koodissa, huono painaa enemmän kuin hyvä.)

## 9. Työmäärä ja katselmointi
Kevyt prosessi (harrastusprojekti): yksi Codex-katselmointi per vaihe. L1 ~1 erä, L2 ~1 erä,
L3 ~1–2 erää, L4a pieni, L4b + L5 isoja (oma suunnitelma ennen toteutusta), L6–L8 omat suunnitelmat.

## 10. Tuotekysymykset (asiakkaan vastaukset 2026-12-04)
1. (L1) Pisteiden painot: "Varmaan painot on helpompi sitten sopia, kun on raakaluvut - toki voidaan
   joillain sopivilla oletuksilla lähteä liikkeelle." → Kaikki hinnoitellaan **sekunteina menetettyä
   aikaa** (vertailukelpoinen eteneminen ja rangaistukset). Lähtöarvot, tarkistetaan raakaluvuista:
   kolari 30 s · keskeytetty ohitus 3 s · jumi 1 s/s · aika hitaamman takana 2 s ilmaista per yhtäjaksoinen jakso, sitten 0,5 s/s (asiakas 5.12.) · läheltä piti
   (paluun aikaväli vastaantulijaan < 1,0 s; asiakas 4.12. "1.5s -> 1s?") 5 s · pidon menetys **0 s
   lisärangaistusta**: vain sen viemä aika (asiakas: "vaikka auto pyörisi ympäri täydessä luisussa, mutta
   ei osu mihinkään ja ajo jatkuu […] onko siinä mitään rangaistavaa? Ehkä ainut, että jos samalla
   reitillä se hidastaa aikaa, niin sitten vain opitaan että ehkä sitä kannattaa välttää"). Episodit
   (pitkäksi ajo, aliohjautuvuus, luisto "lost"/"cost", ABS erikseen) näkyvät raakalukuina, ja jokaiselle
   mitataan myöhemmin sen viemä aika (suunnitellun ja toteutuneen nopeuden ero episodin aikana, L1b/L4),
   jotta oppiminen tietää, mikä luisto maksoi ja mikä ei · aika vastakaistalla **0 s** (asiakas: "Vastakaistaa
   en myöskään ehkä rankaisisi juurikaan. Jos liikennettä on vähän tai näkyvyys on hyvä, niin koko tien
   leveyden käyttö voi parantaa aikaa"; riskin kantaa läheltä piti -rangaistus) · "Perän luistamista en
   välttämättä suoraan näkisi ongelmana, jos auto pysyy kuitenkin hallinnassa." Pisteet palkitsevat
   aikaa, eivät tyyliä: jos luisto on nopeampi, pisteet näyttävät sen.
2. (L5) Reittimuisti: "Earth modin kanssa reittejä tulee niin loputtomasti ja paljon sellaisia jotka
   ajetaan vain kerran, että siinä täytyy vain oppia yleisesti tuota. Mutta sitten jahka siinä saa
   fiksusti merkittyä esim tiettyjä ratoja tai reittejä joihin palata, niin niillä on toki hyvä viilata
   ja kellottaa aikaa jne." → **Pääpaino yleisessä oppimisessa** (L3, L4, L6: toimii kertareitillä).
   **Reittimuisti vain asiakkaan merkitsemille radoille/reiteille** (viilaus, kellotus, ennätykset);
   ei automaattista muistia jokaisesta reitistä.
3. (L5) Käsiajot haamuksi: "Tämähän voisi olla hyvää dataa." → **kyllä, automaattisesti**.
4. (L6) Rohkeussäädin = "ohitan, kun puhtaan ohituksen todennäköisyys > X": "Sopii."
5. (4.12., pelitestin aikana) "opitaan nyt kaikista mahdollisista tilanteista, myös kohtaamisista" →
   periaate §2.7 ja vaihe L2b. Hyväksytty välimalli: turvarajat koodina, kynnykset opitaan, asiakkaan
   käsiajo mallina, varjotila ensin. Täysi päästä-päähän-verkko vain erillisenä kokeena (vaatii
   kymmeniä tunteja dataa, ks. L8).
6. (4.12. illalla) Pitkän tähtäimen tavoite: "jos saisimme hybridinä neuroverkkoa sääntöjen kanssa, että kaikki
   ajosuoritusta parantava oppi osattaisiin säätää lopulta itse, niin olisi aika kova." → **Tavoite on
   itsesäätyvä hybridi:** säännöt suojakerroksena, opitut kynnykset ja myöhemmin pienet verkot (L4b, L6)
   säätävät itse ajon aikana tai ajojen välissä ilman käsihyväksyntää, kukin koodiin kirjatun turvavälin
   sisällä (huono painaa enemmän kuin hyvä, kuten pito-oppi). Ensimmäinen askel: yleinen itsesäätyvien
   kynnysten mekanismi profiiliin (kohtaamiset, odotusajat), sitten mutkat ja ohitukset. Asiakas halusi
   ensin katsoa 4.12. illan varjolokin (ks. PROGRESS 2026-12-04).

## 11. Codex-kritiikki (1 kierros, 2026-12-04)
| # | Taso | Huomio | Ratkaisu |
|---|---|---|---|
| 1 | Kriittinen | L3 avaa käytävän heikolla todisteella (nurmi, jalkakäytävä, ramppi, tolppa; risteysleikkaus vastakaistalle; koettelun ulottuma ja sädebudjetti) | Otettu: jatkuvuus, koko korin pyyhkäisy, lukitus vasta jarrutus- ja paluukattavuudella, fyysinen reuna ≠ kaistajako, materiaali selvitetään (§3 L3) |
| 2 | Vakava | L1:n esto on lokikattavuus; kentät vaihtelevat | Otettu: raakamittarit ensin, puuttuva = tuntematon, kaistaraja- ja paluulokitus, `veh_vl` lukijaan |
| 3 | Vakava | L2 ei voi arvioida parametreja historiasta | Otettu: historia seuloo, A/B-skenaario pelissä yksi parametri kerrallaan; sama L6:lle |
| 4 | Vakava | `VEH.powerEnv` ei tallennu (vahvistettu); persentiili tarvitsee näytehistorian | Otettu: valinnainen validoitu kenttä, historia mukaan, jatko-oppimisen testi |
| 5 | Pieni | L3:n lähtötaso vanhentunut: ulompi koettelu 1 m ja haarojen havainnot ovat jo | Otettu: nykytila kirjattu, skenaariot ensin nykykoodilla |
| 6 | Pieni | L4: luistoton nopeus on alaraja | Otettu: luistoriskin ennuste ensin, ylärajat luistoista ja rajanhausta |

Codex ei arvioinut erikseen L5:tä, L7:ää eikä L8:aa; ne saavat oman suunnitelmakritiikkinsä ennen
toteutusta (§9).
