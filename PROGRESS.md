# Progress

## Päätökset
- 2026-12-13 — q152 (vakionupit tail/gapS/runT + kohtaamisen stop-arvonta) LYKÄTTY, ei koodia. Syy: nupit ovat vakioita tarkoituksella (q131 avaukset: avaus 2 = paluuvara vasta kun avauksen 1 arvoilla on 40 arvontakohtaamista; 13.12. tilanne k 0.8 6, k 0.6 7, side flip 2 / 40 → monen ajon päässä). C2-putkitus (tail/gapS/runT per plan: sovitus, piennarsuunnittelu, probe, ajonaikaiset tarkistukset) tehdään kun avaus 1 lähestyy 40:tä (oppimisraportin 'mfv 3 switch' -rivi). Kohtaamisen 'stop'-arvontaa ei lisätä: asiakkaan linja ("ei jarruta kun ohi mahtuu") ja stop-dataa on säännön haarassa runsaasti (150 %: sääntö stop 237/397 kohtaamisriviä).
- 2026-12-12 — Asiakas: "Tai no, kolarit hyväksytään aluksi, mutta malli voisi oppia fiksusti pikkuhiljaa ne väistämään" → rohkeat oletukset pysyvät, mutta kolareihin liittyvät nupit tehdään vähitellen opittaviksi kolari- ja near-tuloksista (q137), ei kiinteitä varmuussääntöjä.
- 2026-12-12 — Asiakas (sanatarkasti, kysymys → vastaus): "Rajoitetaanko huippuvauhtia sen mukaan, kuinka kaukaa auto ehtii pysähtyä?" → "Ei rajaa" (rohkeus ensin: korjataan turhat jarrutukset, kolarit näissä tilanteissa hyväksytään). "Saako auto ohittaa nurmi- ja sorapientareen kautta?" → "Kyllä, tasainen maa käy" (nurmi ja sora kelpaavat, kun reunatunnistin on todennut maan tasaiseksi ja ajettavaksi; sivuttaisote alustan mukaan). Aiemmin samana iltana: "Voidaan mennä manuaaliopetuksilla alkuun." (ei launchd-ajastusta).
- 2026-12-11 — Mallin vaihe 1 (q131): malli oppii ohituksen kokonaisuutena, avaukset yksi kerrallaan (1: puoli + rohkeus k; 2: paluuvara; 3: sivuväli; 4: runT). Uusi malli ajaa learned-tilassa vasta, kun se on haastajana (50/50 datatilassa) voittanut championin kohtaamistason satunnaistetussa vertailussa (bootstrap, ≥ 150 kohtaamista/haara, ≥ 3 sessiota, kolariosuus ei 0,03 korkeampi). Offline-IPS-portti hylättiin Codex-kritiikin jälkeen (ei näe odotuksia, uusintoja, varasuunnitelmia). Vain opittujen arvojen tiedosto siirtyy PC:lle automaattisesti (asiakkaan päätös); koodisynkka ei enää ylikirjoita sitä.
- 2026-12-11 — Kova rohkeusminimi ja jakajan ylitys eivät koskaan skaalaudu k:lla (vika: datatilan k-arvonta laski myös kovaa minimiä). Datatilan kokeiluosuus 0,25 (oli 0,2), sääntö 10 %, malli 65 %. Paketti C rajattiin avaukseen 1; tail / gapS / runT -putkitus on paketti C2 ennen kuin avaus 2 voi aueta.
- 2026-12-05 — Earth on asiakkaan pääkartta nyt ja jatkossa → mallit ja säädöt opetetaan pääosin Earth-datalla; vaihtelu haetaan Earthin sisältä (sora, kapeat, taajamat/risteykset, moottoritie, sää). Asiakas tuottaa otantoja myös muilta kartoilta: ne pidetään erillisenä tarkistusjoukkona (pitääkö Earthilla opittu muualla), modin pitää toimia kaikilla kartoilla.
- 2026-12-05 — Neuroverkkopolku (docs/nn-research.md): itsesäätyvä hybridi, ensin opittu ohituspäätös ja kohtaamisnopeus; yksi maksimaalisen rohkea "hullu" tyyli joka pyrkii pitämään auton ehjänä; uusi auto ei aja täysiä ennen kuin malli on oppinut sen ajamalla; kaikki tiet; L5 näyttää kierrosajan / A→B-kokonaisajan; PC saa ajaa valvomattomia koeajoja (vastaukset sanatarkasti nn-research.md:n lopussa). Asiakas: ohitus on ollut "melkein aina" mahdollinen letkan perässä → arkuus on pääongelma, kolarit vältetään lopulta.
- 2026-12-05 — Hitaamman auton takana roikkuminen: 2 s ilmaista, sitten 0,5 s/s (asiakas "2s ilmaista ja sitten tuo 0.5s?"; ensin "Shorter, 3 s" ja "puhutaan jo sekunneista, kun se alkaa olla liikaa"). Korvaa learning-plan §10 lineaarisen 0,3 s/s:n.
- 2026-12-04 — Säädetyt arvot otetaan käyttöön vain ajon alussa (ei muutosta kesken liikkeen). `meet_free_gap` pysyy varjossa kunnes pelilokit vahvistavat sen. Jonon keskeytys lasketaan `bad`-tulokseksi vasta, kun auto on lähtenyt kiertämään jonoa (keskeytys vielä odottaessa ei ole näyttöä odotuksesta).
- 2026-12-04 — Pitkän tähtäimen tavoite on itsesäätyvä hybridi (asiakas 4.12., learning-plan §10.6). Ensin itsesäätyvien
  kynnysten mekanismi (`docs/self-tune-plan.md`); tallennus kuljettajakohtaisesti, ei auton profiiliin.
- 2026-12-04 — Ohituksen ensimmäisen valmistelun aikavara: `PASS_AGE0` pysyy 0,5 s:ssa, ja mitattu ajo-aikainen keskiarvo
  (`passAgeEst`) kantaa johtajalta toiselle. Miksi: 1,0–1,2 s:n oletus pidensi jokaista ohitusta ja testeissä tuli nokkakolari (G1b).
- 2026-12-04 — Under-way `no_exit` -keskeytys säilyy: toinen illan tapauksista oli oikea, koska paluurako oli sulkeutumassa.
  Kahden auton ohitus pysähtyvän jonon eteen on rajatapaus jonossa.
- 2026-12-04 — Kun Codexin 5 tunnin ikkuna on punainen, katselmointi ja suunnitelmakritiikki tehdään Opus-agentilla
  (asiakas 4.12.). Codex saa myöhemmin vastapainoksi extratehtävän.
- 2026-12-04 — 0.4.10: kaistatilan leveä kaari ja L3b pois päältä (vakiot TURN_LANE_WIDE, L3B_CUT): Codex löysi kaksi
  kriittistä etäisyyskehysvirhettä; turvallinen ydin julkaistaan.
- 2026-12-04 — Ajoturvarajan (veh_guard) vapautus vain kapean kohtaamisen seisovalle vastaantulijalle (sen omalla
  puolella, tuore liikennekuva, molemmat seisseet 2 s); muut konfliktit arvioidaan edelleen.
- 2026-12-04 — Rohkeassa tilassa seisova jono ohitetaan 3 s jälkeen (asiakas: myös risteykseen jonottavat).
- 2026-12-04 — L3a levennys vain samalle maaston groundmodelille kuin tien keskikohta (sama pito); tuntematon
  materiaali ei levene (olkapääraja poistettu: levennys ilman tunnettua materiaalia hidasti mutkaa).
- 2026-12-04 — L3a: epävarmassa tilanteessa ei levennystä; konservatiivinen pysähdys hyväksytään, levennys vanhan tai
  osittaisen todisteen varassa ei.
- 2026-12-04 — **Oppiminen hybridinä (asiakas avasi 23.11. linjauksen "ei neuroverkkoja" uudelleen):** säännöt
  pysyvät suojakerroksena, oppiminen säätää rajoja; data ennen mallia, varjotila ennen ajoa, autoneutraalit
  piirteet + autokohtainen korjaus. Pisteytyksessä ei rangaista muiden autojen kovasta jarrutuksesta (asiakas).
  Järjestys L1 pisteytys + kiihtyvyyskäyrä profiiliin → L2 ohitusparametrit (historia seuloo, A/B pelissä) →
  L3 todellinen tieleveys ja risteyskulmat → L4 mutkaennustin varjossa → L5 reittimuisti → L6–L8.
  Suunnitelma `docs/learning-plan.md`, Codex-kritiikki 1 kierros (1 kriittinen L3, 3 vakavaa) käsitelty §11.
  Asiakkaan vastaukset §10: pääpaino yleisessä oppimisessa (Earthin kertareitit), reittimuisti vain merkityille
  radoille (kellotus, ennätykset), käsiajot haamuksi automaattisesti ("hyvää dataa"), rohkeussäädin = puhtaan
  ohituksen todennäköisyyden kynnys ("Sopii"); painot raakalukujen jälkeen, lähtöarvot sekunteina menetettyä aikaa.
- 2026-11-29 — **0.4.7 (asiakas 29.11. pelitestin jälkeen):** ohitus- ja hiekkaoppimiskorjaukset rinnakkain samaan
  versioon ("Molemmat rinnakkain 0.4.7"); hallittu luisto mutkassa saa kasvattaa pidon varmuutta ehdoilla (≤ 12°,
  linja ≤ 0,5 m, ei pyörähdystä/vastaohjauksen rajaa, luistohyvitys enintään C 0,5; jarrutus ei nouse) ("Kyllä,
  ehdoilla"); **rohkea ohitus kaikkialle** — myös kun vastaantulijoita on seurannassa ja RS.check hyväksyy kohtaamisen:
  "Rohkea ohitus kaikkialle! Tätä olen varmaan toitottanut kymmeniä kertoja jo." Lisäksi: leveällä asfaltilla letkan
  ohitus (16:25), turhat pysähdykset vastaantulijalle avoimella kaistalla (16:25, 16:26), ja "tiukat" risteykset pitää
  leikata ajoissa ("ne eivät vielä kertaakaan ole olleet oikeasti niin tiukkoja kuin visualisointi on näyttänyt").
  Riskitaso: "Ei tässä kuitenkaan olla mitään oikean elämän itseajavaa robottia tekemässä. Tässä ei kukaan kuole, jos
  AI kolaroikin" → "Sinun tasollesi": marginaalit asiakkaan puhtaiden ohitusten mukaan (reserveTail ~0,5 s, passReach
  600, S pientareen ohitus luodatulla maalla); satunnainen kolari hyväksytään, testeissä ei järjestelmällisiä kolareita.
- 2026-11-29 — **Tuotelinja (asiakas 29.11.): "Kyllä, sanoisin että Fearless ajaa eri maastot maastoon kuuluvalla
  kilpa-ajajan tyylillä"** = joka alustalla sen alustan kilpakuljettajan tyyli (hiekka/sora: rallityyli — hallittu
  luisto, kaasulla ohjaus, sutiminen; asfaltti: ratatyyli). Ensimmäinen askel: pidon oppiminen ei rankaise hallittua
  luistoa/sutimista löysällä alustalla (Jono 28); tarkoituksellinen rallityyli on iso oma ominaisuus (suunnitelma +
  Codex-kritiikki ennen koodia).
- 2026-11-29 — **0.4.6 rohkeus (asiakas 29.11. "AI ei uskalla ajaa rohkeasti eikä ohittele", "Kyllä, kaikki"):**
  T `reserveTail` 2 → 1 s, B `boldSightSlack` 40 → 100 m (seisova johtaja/jono `boldSightSlackStill` 40 m), G
  `passGain` 2 → 1 m/s; EI R (passReach 600, vaatii varjoajon) eikä S (pientareen ohitus). Päätösviive: odottava
  ohitus tarkistetaan joka kierros, luodattu linja käytetään uudelleen (strict / between / lineShift), aloitus
  vahvistetaan kahdella kierroksella; uudelleenkäytetty linja ylittää keskiviivan vasta oman taustaluotauksensa ok:n
  jälkeen, muuten perutaan ennen keskiviivaa ("ground_late"; Codex L1/L2). Kapea hiekkatie: kohtaamisen aikana ei
  mutkan pidonhakuvaraa omaan reunaan, soratien asfalttipaikka ei ole tien reuna, narrow-pysähdys ei välky.
- 2026-11-29 — **0.4.5 ohitusrohkeus (asiakas 28.11. "Kyllä, rohkeammin"):** rohkea näkyvyys (`boldSightSlack` 40 m,
  style.lua): kun vastaantulijaa ei ole seurannassa ulottuman yli ja liikennekuva on hyvä, riittää näkyvyys
  needSpawn − 40 m (pienin löysäys, joka käänsi kaikki viisi ≥ 3 s varjopidätystä); kova alaraja `reserve.boldNeed`
  (oma pysähtymismatka, `BOLD_A` 0,8 × 0,95 g) pysyy. Respawnin kohtaamispiste `spawnPad` 30 → 10 m.
- 2026-11-29 — **0.4.5 PD paluu letkan väliin:** paluu kahden auton väliin, kun eteen jää seurantaväli ja ohitetulle
  taakse vähintään `pass.REAR_T` 0,8 s; muuten ryhmäohitus. Väliauton jarrutus paluun aikana tai 3 s sen jälkeen
  (`VEH.gapRoom`): pysähdys mitoitetaan käytettävissä olevaan tilaan × 1,15 eikä täyteen jarrutukseen, jotta takana
  myöhään reagoiva ohitettu auto ehtii pysähtyä; täysi jarrutus vain kun tarve sen saavuttaa; vahti ennallaan.
- 2026-11-29 — **0.4.5 PF ABS:ton auto ja esteet:** ABS:ton auto aloittaa jarrutusarviolla `NOABS_STOP_SHARE` 0,35
  (alle jokaisen mitatun auton; vaje laskee lisää), esteen pysähdys ja tutkanopeus suunnitellaan `OBS_STOP_SHARE`
  0,8:lla stopCapista (= DEFICIT_RATIO, jotta 0,8–1,0 jarruttava auto mahtuu suunnitelmaan).
- 2026-11-29 — **0.4.5 PG jyrkkä risteys:** auton kääntösädettä jyrkempi risteys kierretään leveämmin luodatun
  tasaisen maan kautta koko auton pyyhkäisyalueella (verho, myös ulostuloa pitkin) noin 4 m/s; linja liittyy
  luodattuun linjaan `TURN_BLEND` 5 m ennen kaistaa; maan kelpaamattomuus tai lyhyt ulostulo → hallittu `turn_room`-
  pysähdys. Kolmen pisteen käännös jonoon.
- 2026-11-29 — **Nokkakolari ryhmäohituksessa tunnetuksi rajaksi, ei korjattu 0.4.5:ssä:** toistuu jo ea147eb:llä
  (ennen PD:tä), joten ei PD:n regressio; korjaus seuraavaan versioon (HANDOFF Jono 22).
- 2026-11-28 — **Pelitestin 28.11. tuotepäätökset (asiakas):** (1) kapealla tiellä nokikkain jäänyt auto saa peruuttaa
  hitaasti lyhyen matkan (≤ ~1,5 m/s, ≤ ~10 m, vain kun takana on tyhjää) päästäkseen kiertämään; ensisijaisesti
  pysähdys kauempana. (2) Ohitusnäkyvyys mitataan auton katon korkeuteen 1,3 m (ennen 1,0 m): penkan ja loivan harjan
  takaa näkyvä katto riittää; oikeat autot tunnetaan seurannasta. (3) Varjoloki käsiajoon: modi kirjaa käsiajossa mitä
  näkisi ja päättäisi. (4) Kurkistusohitus (asiakkaan idea) jonoon; seniori: varjolokin datan jälkeen.
- 2026-11-28 — **Respawn-malli rohkea (asiakas, "Bolder (1 s)"):** näkymättömissä respawnaava auto oletetaan
  levosta (`spawnV0 0.5`, `spawnA 3`); 330 m:n näkyvyydellä ohitus alkaa 1,0 s eikä 13,9 s. Hyväksytty riski: Earthin
  lokin respawneista 18 kpl lähti 10–21 m/s:iin ~1,1 s:ssa, joten sellainen auto voi tulla mallia nopeammin; näkyviin
  tultuaan ohituksen omat tarkistukset hoitavat sen. Varovainen verhokäyrä `spawnV0 13` yhden avaimen päässä, ja se on
  myös `reserve.lua`:n oletus tyylille, jossa avainta ei ole (seniori: tuntematon tyyli → varovainen).
- 2026-11-28 — **5e/5f-liikennepaketin katselmointikierrokset suljettu (seniori):** Codex-uusintoja 6 (kierrokset 3–6
  korjasivat velBad-, liikennekuva-, respawn-, vyöhyke- ja yhdistetyn varauksen tapaukset). Hyväksytyt rajat: autosta
  alkavan kohtaamisvyöhykkeen pientareen katto alkaa kohtaamisalueelta (aikaisempi katto rikkoi tapauksen D: kontakti
  tai 0,01 m väli); liikennetiedon katkos ohituksen aikana ±20 cm keskiviivasta voi keskeyttää tai jatkaa (sama
  ylitystesti kuin passStepissä; ennen kierrosta 3 katkos ei keskeyttänyt lainkaan). Respawn-malli varovainen kunnes
  asiakas päättää (rohkea `spawnV0 0.5`: 330 m -tapaus 13,9 → 1,0 s; asiakas valitsi rohkean, ks. yllä).
- 2026-11-24 — **Hallittu luisu ja sutiminen sallittu kaikilla pinnoilla (asiakas):** hallittu luisu on hyväksyttyä ajoa
  eikä opeta pitoa alas; vain hallitsematon (suistuminen, pyörähdys) on pidon menetys. Ratkaisee aika: hidastava
  luisu tai sutiminen ei kannata.
- 2026-11-24 — **Tieltä pois vauhdissa sallittu (asiakas):** kapealla tiellä vastaantulijan tai esteen ohi auto saa ajaa tien
  ulkopuolelle myös vauhtia hiljentämättä, kun maasto on todettu tasaiseksi ja esteettömäksi (pelitesti: hiekkatie + pelto).
- 2026-11-21 — **v0.1 = vaihe 0 -selvityspaketti** (asiakkaan valinta): selvitysmodi + Python-aivojen runko. AI-ajo vasta v0.2:sta alkaen, kun rajapinnat on varmistettu pelissä.
- 2026-11-21 — **Siirto Mac ↔ PC: SSH + rsync** (`tools/sync_mod.sh`, `fetch_logs.sh`, `fetch_game_lua.sh`, asetukset `tools/local.env`).
- 2026-11-21 — **Peli aloittaa yhteyden, aivot vastaavat lähdeosoitteeseen** (UDP, aivot kuuntelevat porttia 47800). PC ei tarvitse avointa sisääntuloporttia.
- 2026-11-21 — **Python-aivot vain stdlibillä** (ei riippuvuuksia, testit `unittest`). Lisätään riippuvuuksia (numpy, PyTorch) vasta kun oppiminen alkaa.
- 2026-11-21 — **Verkko vain GE-Luassa**, ajoneuvo-Lua lähettää anturidatan GE:lle `queueGameEngineLua`-kutsulla omalla Lua-literaalisarjoittimella.
- 2026-11-21 — **Selvitysmodi on puolustava:** jokainen pelin rajapinta kokeillaan `pcall`illa ja tulos kirjataan; puuttuva rajapinta on löydös, ei kaatuminen.
- 2026-11-21 — **LuaJIT Macille** (Homebrew, asiakkaan lupa): syntaksitarkistus ja simuloitu ajo valepelirajapinnoilla ennen pelitestiä.

- 2026-11-21 — **Earth-ajo siirtyy huomiseen** (asiakas): ajetaan, kun RX 7900 GRE on taas kiinni. v0.2 tehdään ensin vakiokartalla.
- 2026-11-21 — **v0.2 = tiekartan vaiheet 1+2: pelin oma AI ajaa GPS-reitin, modi tuo rungon** (asiakas antoi seniorin valita). Rungossa: sidottava toiminto, tilakone MANUAL/AI, välitön ohjauksen palautus, vahtikoira ja lokitus. Miksi: rajat tunteva oma ohjain tarvitsee ensin autoprofiilin (vaihe 3). Turvaketju testataan tunnetulla kuljettajalla, ja lokit antavat vertailukohdan omalle AI:lle.
- 2026-11-21 — **Käynnistys sidottavalla toiminnolla** (asiakas): Options → Controls, PS4-nappi tai näppäin. Tila näytetään ruutuilmoituksena. UI-paneeli myöhemmin.

- 2026-11-21 — **v0.2:n ajoasetukset** (asiakas): aggressiivisuus 0,6 ja +/−-napit (0,3–1,0, välein 0,1), lokitetaan kaikki ajo, ei nopeuskattoa, koko tien leveys (`driveInLane off`) ja liikenteen väistö (`avoidCars on`).
- 2026-11-21 — **v0.2:n ajokerran totuus on autossa** (Codex-kritiikki): `rajalla_vdrive` omistaa ajokerran tunnisteineen, GE vain peilaa sitä. GE ei koskaan vastaa luovutukseen disable-kutsulla, eikä vierasta AI:ta pysäytetä. Suunnitelma: `docs/v0.2-plan.md`.
- 2026-11-22 — **v0.2:n Codex-ristiinkatselmointi** (1 kriittinen, 8 vakavaa, 2 pientä; korjaukset commit `8825b0d`, kaksi tarkistuskierrosta). Seniorin linjaukset: vahtikoiran 0,25 s:n ruutuaikaraja säilyy, koska yksittäinen nykäysruutu ei saa pysäyttää ajoa (GE:n lyönti tulee ruudun viiveellä). Ajokerran maali sidotaan ajokertaan: vaihtunut GPS-maali tai `status`-vastauksesta peilattu ajokerta = ei saapumisvaihetta, ja AI:n oma reitin loppu pysäköi. Lokin kirjoitusvirheen jälkeen erä yritetään uudelleen (`log_retry`), ja kaksoiskappaleet karsitaan analyysissä.
- 2026-11-22 — **Uusi nimi: Fearless Driver** (asiakas valitsi neljästä vaihtoehdosta). Vaihto tehdään v0.3:n alussa selvitysmodin poiston yhteydessä, myös sisäiset tunnisteet: yksi läpikäynti, selvitysmodi pysyy koskemattomana Earth-ajoon asti, ja napin uudelleensidonta tehdään kerran.
- 2026-11-22 — **Käsijarru luovutuksessa ei ole koskaan pelaajan tallennettu arvo** (0.2.1, Codex-katselmointi): pelaajan otto jättää sen pois päältä, ja vain ei-pelaajan luovutus STARTING-tilassa palauttaa ajoa edeltäneen tilan. Varapolun tunnistus (`pollTick`) reagoi vain muuttuneisiin `lastInputs`-arvoihin. Hyväksytty rajoite: hookit ohittava syöte samassa ruudussa, jossa auto pysäköityy, voi hukkua (ei tunnettuja tällaisia polkuja; seuraava painallus vapauttaa).
- 2026-11-22 — **v0.3 = autoprofilointi + oma ohjain ilman liikennettä** (asiakas, tiekartan vaiheet 3+4), testiauto bx. Mukana selvitysmodin poisto, nimenvaihto Fearless Driveriksi ja lokin kevennys.
- 2026-11-22 — **Earth-selvitysajo ohitetaan** (asiakas): selvitysmodi poistetaan v0.3:ssa, Earth testataan myöhemmin uudella modilla (vaihe 8).
- 2026-11-22 — **Kevyempi prosessi** (asiakas): "hauska kokeilla" -projekti, ei myyntiin. Yksi Codex-katselmointi per ominaisuus, uusintakatselmointi vain kriittisille, teoreettiset reunatapaukset kirjataan rajoitteiksi. Testit, commitit ja HANDOFF säilyvät.
- 2026-11-22 — **v0.3:n tuotevalinnat** (asiakas): profilointi millä tahansa kartalla ja oppiminen ajon aikana, hiekkatiet huomioon · yksi AI-nappi + kuljettajan valinta ja yhden napin takaa avautuva valikko · raja opitaan mahdollisimman hyvin ja nousee dynaamisesti kohti 100 %:a · jokainen kokoonpano (tehoversio, säädöt) on oma autonsa · oma AI kieltäytyy liikenteestä aluksi, liikenteen huomiointi pian (v0.4). Visio myöhemmäksi: muut AI-autot fiksummiksi ja ihmismäisemmiksi (ajotyylit, onnettomuuden kiertäminen).
- 2026-11-22 — **Esteentunnistus v0.3:een** (asiakas, Earth-ajojen jälkeen): osaan 2 molemmille kuljettajille (säteet reittiä pitkin auton VM:ssä, oma AI pysähtyy 5 m ennen estettä, pelin AI siirtyy pysähdykseen), väistö osaan 5. Lisäksi 0.3.0-korjaus (seniori): pelin AI:n reitti lähetetään uudelleen tieverkon muuttuessa, ja jumi-, peruutus- ja vauriovahti pysäyttävät ajon. Suunnitelma §5.5–5.6.
- 2026-11-22 — **v0.3:n tekniset linjaukset** (seniori, Codex-kritiikki 1 kierros): suunnitelma `docs/v0.3-plan.md`. Oma AI kirjoittaa suodattimella `"FILTER_AI"` ja lähteellä `"fearless"` (ohittaa pelaajan ohjausavustimet). Valikko on pelin pikavalikko (`core_quickAccess`, toimii PS4-tatilla). Profiili kokoonpanon tiivisteellä, alustat pelin materiaalinimillä. Raja-arviossa kolme suuretta (mitattu kyky, arvio, luottamus), ja `f = katto·(0,70 + 0,30·c)`. Järjestys: pohjatyö → oma AI → profilointi → oppiminen → ajolinja.

- 2026-11-22 — **v0.3.1 t3: kuljettaja on vdriven taustaosa** (`fearless_vgame` = pelin AI, `fearless_vown` = oma). Taustaosa palauttaa toiminnon (`started`, `fail`, `stop`, `park`, `handover`, `foreign`, `ai_disabled`), ja vdrive toteuttaa sen, joten kaikki lopetukset luovuttavat samalla tavalla. Pelin AI:n koodi siirtyi vgameen: `vdrive.lua` 1152 → 1057 riviä.
- 2026-11-22 — **Säätö ja kalibrointi lukevat toteutuneen ohjauksen `electrics.steering_input`ista** (nopeusrajoittimen jälkeen). Suunnitelman §5.2 sulkeissa mainittu `input.state.steering.val` on pyydetty arvo.
- 2026-11-22 — **STARTING-todiste: kanavan `source` asetetaan merkkiin `"fearless_pending"` ennen omaa kirjoitusta**, koska source säilyy kirjoitusten välillä. Kesken alkava esto havaitaan (`input_blocked`).
- 2026-11-22 — **Ohjauksen kalibrointi (~1,4 s pyyhkäisy ±0,4 paikallaan) ajetaan DRIVING-tilassa**, koska todisteen raja on 0,5 s. Liikkeellä aloitettaessa G0 arvataan ratin lukosta (lock/15), ja se tarkentuu ajon aikana pyörän kulmasta. K arvioidaan kiertonopeudesta.
- 2026-11-22 — **Polkimien skaala on vakio** (kaasu 4, jarru 10 m/s²), koska jarrun momentti ei pienene pidon mukana. μ:n mukaan skaalattu jarru lukitsi liukkaalla. Nopeusprofiili lasketaan eteenpäin auton nykyisestä nopeudesta, muuten nopeussäätimen integraattori kyllästyi ja jarrutus jäi vajaaksi.
- 2026-11-22 — **Maali ja ikkunan loppu koskevat auton viitepistettä**: takaakseli (jota profiili seuraa) pysähtyy |takaakseli| + 1 m aiemmin.
- 2026-11-22 — **v0.3.1 t4: GE leikkaa oman AI:n ikkunan elävästä GPS-reitistä** (`fearless/window`): alku 10 m auton takana (takaakseli projisoituu ikkunaan), pituus `max(300, v²/6·1,5 + 100)` ≤ 1 500 m, pisteet ≥ 1,5 m välein, hw = solmun `radius`. Oma AI seuraa nykyistä GPS-reittiä: jos pelaaja vaihtaa määränpään kesken ajon, ajo jatkuu uuteen määränpäähän (pelin AI pitää v0.2:n tapaan omat solmunsa). GPS-reitin kadotessa ikkunoita ei lähetetä, ja auto pysähtyy viimeisen ikkunan loppuun (`path_end`).
- 2026-11-22 — **Ikkunan seq = GE:n kello millisekunteina** (`os.clockhp`), koska kello jatkuu GE:n Lua-uudelleenlatauksen yli: Ctrl+L:n jälkeen adoptoitu oma ajo saa heti ikkunan, jonka auto hyväksyy.
- 2026-11-22 — **Oletuskuljettaja on oma AI** (valikko ja muistettu valinta tehtävässä 6). `setDriver(nimi, hiljaa)` koskee seuraavaa ajoa; hiljainen muoto asetusten palautukseen. v0.2:n GE-testit asettavat pelin AI:n.
- 2026-11-22 — **`traffic_on`**: `gameplay_traffic.getState()` ≠ `"off"` tai liikenneautoja > 0, tai `gameplay_parking.getParkedCarsAmount()` > 0. Puuttuva laajennus = pois.
- 2026-11-22 — **Oman ajon Ctrl+R-varapolku on `status`-kysely** eikä `reclaimStop` (joka on pelin AI:n polku ja hylättäisiin, koska pelin AI on pois päältä). Palautunut ajo jatkuu pysähdyksenä, palautumaton päättyy GE:ssä MANUAL-tilaan.
- 2026-11-22 — **v0.3.1 t5: esteentunnistus `fearless_vobstacle` (auton VM), molemmat taustaosat kutsuvat sitä** (`begin`, `setPath`, `tick`, `finish`). Skannaus alkaa auton keulasta (`obj:getFrontPosition`, pelin AI:n `ego.pos`). Lähin 60 m skannataan joka ruudussa niin, että säteiden korkeudet 0,5 ja 1,0 m vuorottelevat ruuduittain (suunnitelman "joka ruudussa vuorotellen"). Kauempi osa skannataan paloina niin, että jokainen kohta tulee skannatuksi 4 kertaa sekunnissa. Valeautolla säteitä on noin 3 900/s 24 m/s:ssa.
- 2026-11-22 — **Pelin AI saa saman ikkunan erillisellä `setPath`illa heti käynnistyskomennon jälkeen** (käynnistyskomento ei muuttunut) ja sen jälkeen 0,5 s:n / 50 m:n välein. Karttapäivityksen jälkeen ikkuna tulee ajastimella, ja 0.3.0:n uudelleenreititys on ennallaan. Pelin AI:lle skannaus seuraa auton nykyistä sivupaikkaa tiellä, koska ajolinja on pelin AI:n oma. Pysähdysraja on `1,3 · v²/(2a) + 10 m`, missä `a = 0,8 · 0,95 · μ · g` (pelin AI:n stop-tila jarruttaa μg:llä). Oma AI käyttää omaa sallittua hidastuvuuttaan, ja sen profiili päättyy 5 m keulan eteen.
- 2026-11-22 — **Skannaus ei koske ajoa, jos auto on ikkunan tien ulkopuolella** (|sivu| > hw + 2 m), koska pelin AI ajaa omia solmujaan, kun GPS-määränpää vaihtuu kesken ajon. Jos säteenheitto epäonnistuu, skannaus sammuu siltä ajolta ja virhe menee lokiin (`obstacle_scan`), mutta ajo jatkuu. Osumatapahtumat on rajattu 10:een sekunnissa. Tilasto `scan` lähetetään 60 s:n välein (log_stats-tahti) ja ajon lopussa.
- 2026-11-22 — **v0.3.1 t6: valikko `fearless_menu`** = pelin pikavalikon sivu `/root/sandbox/fearless/` (myös hiekkalaatikon kategoria) ja `/fearless/settings.json`. Arvot omistaa `fearless_main` (setterit `setDriver`, `setAggression`, `setCap`, `setObstacles`, `setShowLine`, hiljainen muoto palautukseen), ja valikko tallentaa, kun main ilmoittaa muutoksesta (myös aggressionäppäimet). Sivun generaattori ajetaan aina kun mikä tahansa pikavalikon sivu aukeaa, joten se ei saa koskaan heittää virhettä (pcall). Rekisteröinti latauksessa ja koukussa `onRegisterQuickAccessMenus` (uniqueID → ei tuplia).
- 2026-11-22 — **Rajan katto osassa 2: f = min(0,70, katto)** (50–100 %, askel 10 %, oletus 100 %). Katto vaikuttaa siis vasta alle 70 %:ssa, kunnes oppiminen (osa 4) nostaa f:ää. Ajon aikana `setCap` (vdrive välittää vownille), profiili seuraa heti. **Esteentunnistuksen kytkin koskee seuraavaa ajoa** (ajo pitää aloitusasetuksensa, ei puolivälin tilasotkua).
- 2026-11-22 — **Ajolinjan piirto omaan auton laajennukseensa `fearless_vdraw`** (vdriven riippuvuus): vain näyttö, lukee `fearless_vown`in ja `fearless_vobstacle`n `debugState`n, piirtää `onDebugDraw`issa (pallot 4 m välein 200 m eteen, väri = suunniteltu nopeus, punainen pallo = pysähdyskohta, magenta = este). GE lähettää kytkimen jokaisen ajon alussa ja asetuksen muuttuessa.
- 2026-11-22 — **Oman AI:n huippunopeus sidotaan esteentunnistuksen kantamaan, kun tunnistus on päällä** (`obstacle.maxSpeed`): kantama on enintään 300 m, joten nopeus rajataan niin, että `reach(v) − v · 1 s ≥ v²/(2a) + 5 m` (vahvistukseen 1 s, väli 5 m). Asfaltilla noin 160 km/h, soralla noin 120 km/h. Miksi: Codex-katselmointi, valeautolla soralla 210 km/h ajanut auto ylitti esteen 50 km/h. Pelin AI:lle ei kattoa (0.2:n linjaus "ilman nopeuskattoa"), joten sen esteen havainto voi myöhästyä yli ~150 km/h:ssa (kirjattu rajoitteeksi).
- 2026-11-22 — **Reittiprojektio valitsee segmentin 3D-etäisyydellä, kun auton korkeus tiedetään** (`path.project(..., z)`); sivupoikkeama ja etäisyys pysyvät vaakatasossa. Miksi: reitti voi kulkea sillalla oman aiemman osansa yli, ja pelkkä XY-projektio hyppäsi 0,7 m:n sivupoikkeamalla sillalle (Codex).
- 2026-11-22 — **Vieras AI oman ajon aikana:** `stop`-tila → täysi luovutus (pelin AI ei aja silmukkaa tilasta `disabled` → `stop`); ajava vieras AI → ajo päättyy ja pelaajan vaihteistotila palautuu, kun AI kytketään pois (`pendingGearbox`, säilyy Ctrl+R:n yli). Pysäytyksen aloituksen virhe → luovutus (`driver_error`).
- 2026-11-22 — **Ajetaan niin lujaa kuin mahdollista; ennakoitava hallintaan, yllätys saa yllättää** (asiakas Earth-testissä, kun oma AI jäi 160 km/h:iin): tutkan näkemä este pysäytetään aina, mutta kolari tutkan ulkopuolelta tulevasta tai liikkuvasta asiasta on hyväksytty ja jopa hauska. Siksi oma AI pysähtyy esteelle hätäjarrutuksella (0,8·μ·g), kun rauhallinen ei enää mahdu, ja nopeuskatto nousee noin 210 km/h:iin (0.3.2). Suurin osa esteistä voidaan kiertää (väistö, osa 5), jolloin pysähdystä ei tarvita. Tavoite on auton oma huippunopeus: "jos auto kulkee 400 km/h, se saa suoralla sen saavuttaa". Siihen tarvitaan oman AI:n 70 m/s:n katon poisto ja noin 1 km:n tutka; tutkan hinta katsotaan 0.3.1-testin `scan`-tilastoista.

- 2026-11-22 — **Oman AI:n polku silotetaan käytävässä ±0,75 m reitistä** (`path.build` `corridor`, taivutusenergian minimointi, ikkunan alku 30 m auton eteen kiinnitetty edelliseen polkuun). Syy: Earthin reittisolmujen sivuheitto teki haamumutkia, jotka jarruttivat suoralla (asiakkaan havainto, lokit 22.11.). Yksi geometria ohjaukselle, profiilille ja tutkalle; per-näyte `dev` = poikkeama reitistä.
- 2026-11-22 — **0.3.3 väistön integraatio: kaksi polkua omalle AI:lle.** `st.win` = GE:n tieikkuna (maali, ulosajovahti, seuraavan ikkunan ankkuri), `st.path` = ajopolku = ikkuna tai väistön aikana jäädytetty manööveriviiva ommeltuna ikkunaan (rakennetaan joka ikkunalla). Ohjaus, profiili, tutka ja piirto käyttävät ajopolkua; tutka ohittaa väistettävän esteen (id + footprint). Tilakone omassa moduulissaan `fearless/evader`. Uusi este väistön aikana saa pysähdyssuunnitelman, ja päätös tehdään vasta väistön valmistuttua ("jatko samalla puolella" ei 0.3.3:ssa). Ulosajovahti tie-koordinaateissa: sallittu käytävä levenee manööverin sivupoikkeaman verran (`pR = max(0, ℓ − hw)`). Ompelun epäonnistuessa väistö ajetaan vanhalla polulla ja uusin ikkuna otetaan käyttöön lopussa.
- 2026-11-22 — **Koettimen ulottuma pientareelle 3 → 4 m** (`probe.P_MAX`): koko tien täyttävän esteen kierto vaatii pientareelta ≥ auton leveys + 2·0,6 + 0,15 ≈ 3,05 m vapaata, eikä 3 m riittänyt koskaan (asiakas: kierto "reilustikin pientareelta"). Hinta ~15 % lisää solukoettimen säteitä (1 818 / 16 ruutua).
- 2026-11-22 — **Este, jota ei osuttu edestä, on pitkä** (ei väistöä): tutka voi vahvistaa matalan pitkän esteen sen katolta, jolloin koettimen etusäteet alkavat esteen sisältä ja pituus jää näkemättä (simulaattorissa kosketus 12 m laatikkoon).
- 2026-11-22 — **0.3.3 katselmoinnin korjaukset (Codex: 2 kriittistä, 1 vakava, 1 pieni):** tutka pudottaa väistön aikana vain ohitettavan esteen jalanjäljen osumat (+0,3 m) jo ennen seurantaa (`evader.skipsHit`), ja klusteri, joka saa osuman sitoutumisen jälkeen (`cl.last > rec.clock`), on uusi este, vaikka id olisi sama. Syy: seuranta yhdistää osumat pelkällä s:llä, joten viereinen tolppa samalla s:llä liittyi ohitettavaan klusteriin ja jäi näkymättä (simulaattorissa kosketus). Jalanjälki jäädytetään maailmankoordinaatteihin suunnitteluhetkellä viivan kanssa (ikkunan vaihto siirsi sitä). Maastokoettimeen viides säde keskelle: porras = keskikohta poikkeaa pyöräurien välisestä suorasta yli 0,1 m (sivukaltevuus menee läpi). Väistö pois tai pelin AI → ei koettimia. Koetin, joka ei näe tutkan vahvistamaa estettä (`own = false`), hylkää väistön (`unseen`).
- 2026-11-22 — **Valikon kytkin "Obstacle evasion"** vain omalle AI:lle, seuraavasta ajosta (kuten esteentunnistus), `settings.json` ennallaan versiona 1 (puuttuva kenttä = oletus päällä). Väistö vaatii esteentunnistuksen.
- 2026-11-22 — **Oma luistonesto (TCS) pelin AI:n kaavalla, kolmella poikkeamalla** (asiakas: AI:n pitää ajaa "auton luistonestolla tai ilman sitä kaasua säätelemällä ja vasta-ohjaamalla"): luistovara 0,5 + 0,1 v (muuten normaali renkaan luisto leikkasi 5–11 % kaasusta), leikkaus 10/s ja palautus 2/s (ai.lua:n 0,4/0,9 leikkaa 2,5 s:ssa, spinni syntyy kymmenyksissä), mitataan vain kaasulla. Myös paikallaan (ai.lua ei): sutiva pyörä leikataan, pitävä avaa → auto pääsee liikkeelle pysähdyksen jälkeen.
- 2026-11-22 — **Vastaohjaus:** takarenkaiden sivuluisto 4° → 10° painottaa ohjauksen kulkusuuntaan (etuakselin kulkusuunta + etuajo 0,1 s + ≤ 5° etuluisto kohti polun kiertonopeutta), kaasu × (1 − 0,7λ), jarruun ei kosketa. Etuluisto 5° (valeauton renkaan huippu ~6°): 3° käytti vain puolet etuakselin sivuvoimasta. Hiekkakaarteen 1,0 rad/s heitossa ~16° sivuluisto on fysiikan raja (u·r ohittaa akselivoimat) — testi mittaa kierron pysähtymisen ennen pidon paluuta.
- 2026-11-22 — **Törmäysvahti sietää kevyet osumat** (asiakas: "Sietää kevyet osumat"): pysähdys, kun vaurio +15 000 / 1 s, tai isku: vaurio +1 000 ja samassa 0,5 s:ssa nopeus −8 m/s tai pysähdys (< 1 m/s vähintään 3 m/s:sta). Lokit: puu-osuma 4 856, oikeat kolarit 28 000+. Koskee myös pelin AI:ta.
- 2026-11-22 — **Jonon järjestys** (asiakas): 0.3.4 huippunopeus → 0.3.5 pidon oppiminen ("Heti 0.3.4:n jälkeen") → 0.3.6 ajolinja.
- 2026-11-22 — **Näytteen `plan.lim` (0.3.4):** profiili merkitsee jokaiselle näytteelle sitovan rajan (curve / crest / vmax / end / none = eteenpäin ajo eli moottori), vown tarkentaa: `reach` = tutkan ulottuma laski vMax:n, `obstacle` = havaitun esteen pysähdys, `end` = maali tai pysähdys, `window` = ikkunan loppu. Suunnitelman `obstacle`-nimi jaettiin kahtia, jotta lokista erottuu, rajaako tutka vai este. `win_dump` vain lokiin (aivolinkin datagrammi 16 kB ei riitä 800 pisteelle).
- 2026-11-22 — **Ikkunaketju (0.3.4 tehtävä 2):** ikkunan pisteet autolle **litteänä taulukkona** `{x1,y1,z1,hw1,x2,…}` (1 cm, hw 0,1 m, hw 0 = puuttuu; purku `fearless/window` `unpack`, joka palauttaa vanhan muodon ennallaan) — nimetyt kentät ~52 t/piste ylittäisivät 24 kB:n 600 pisteellä, litteä ~30 t (pahin tapaus 20,0 kB). Absoluuttiset arvot eikä senttierotuksia: yksinkertaisempi ja luettava, mahtuu. Harvennettu ikkuna on mutkissa jänteiden verran (< 1 m) lyhyempi kuin reittimatka; `goalDist` pysyy reittimatkana. Harvennuksella 2,6 km ei yllä 600 pisteeseen (~503) → kokotesti kytkee GE:n harvennuksen pois. Ankkuritesti suoralla (sivuheitto ±0,1 m), koska loivat mutkat 111 m/s:ssa ovat tehtävän 4 asia (K-oppiminen ei käynnisty, kun ohjaus < 0,03: R 5 km → 3,8 m sivuvirhe, vanha käytös).
- 2026-11-22 — **Tutkan ajoitus (0.3.4 tehtävä 3):** säteiden budjetti **200 estesädettä/ruutu** (lähi + kauko; pinta- ja koetinsäteet erikseen), ulottuman katto = mitä yksi 1/FAR_HZ-pyyhkäisy kattaa budjetilla ruutuajan arviolla (ruutuaikojen ylämediaani ~1 s; yksi nykäys ei liikuta, pysyvä fps-pudotus laskee ~1 s:ssa). `tRev = max(2 dt, 1/FAR_HZ + dt)`, vahvistusikkuna `max(0,5, 2,5 tRev)`, `tConfirm = ikkuna + tRev`; kaukokursori on autoon sidottu eikä nollaudu ikkunan vaihdossa (nollaus venytti välin 0,625 s:iin), viipaleet jatkuvat tiellä (`+ v·dt`), pyyhkäisy 5 % FAR_HZ:ta nopeampi. Seuraus: tutkan huippunopeus riippuu fps:stä — asfaltilla 15/20/24/50/60/68 fps → 63/73/80/118/129/138 m/s (asiakkaan PC Earthissa ~50 fps → riittää 111 m/s:iin). Vanha tutkatulos ei nosta nopeutta (ruutu ilman skannausta pitää vMax:n), uudelleenrakennus vMax:n pudotessa > 0,5 tai noustessa > 2 m/s. Tutkan vika → oman AI:n pysähdys `scan_failed`; pelin AI jatkaa.
- 2026-11-22 — **Ulottuma normaalilla jarrutuksella, takuu hätäjarrutuksella** (poikkeama suunnitelman §3.2:sta / Codexin huomiosta): `reach()` mitoitetaan oman AI:n normaalilla rajalla `limit()` ja leikataan budjetin katolla; huippunopeuden takuu (`maxSpeed`) lasketaan hätäjarrutuksella ja samalla katolla. Koska `limit() ≤ emergency()`, ulottuma ei ole koskaan lyhyempi kuin hätäpysähdyksen tarve, ja 0.3.3:n loivat pysähdykset säilyvät (30 m/s: este näkyy ~195 m:stä, hätäjarrutuksella mitoitettuna vain ~138 m:stä → kovia jarrutuksia arkinopeuksilla). Budjetti rajaa kustannuksen.
- 2026-11-22 — **Jarrutuksen myötäkytkentä ennallaan (0.3.4 tehtävä 4):** suurella nopeudella oma AI jarruttaa suunnitelmaa kovemmin (1,2 km:n este 111 m/s:ssa: huippu 9,3 m/s², suunnitelma −5,1), koska `BRAKE_FULL` = 10 m/s² aliarvioi valeauton jarrun (14) eikä myötäkytkentä tunne ilmanvastusta (~2 m/s² 111 m/s:ssa); nopeussilmukka korjaa jälkeen. Suunta on turvallinen (pysähtyy aiemmin), ja jarrujen ja ilmanvastuksen todellinen teho vaihtelee autoittain → ei viritetä valeautoon. Jarrun ja vastuksen oppiminen ajon aikana kuuluu 0.3.5:een (pidon oppiminen); väärin opittu jarru olisi vaarallinen suunta, joten se tehdään testien ja rajojen kanssa.
- 2026-11-22 — **Ohjaus suurella nopeudella (0.3.4 tehtävä 4):** lookahead `clamp(0,6 v + 4, 6, 90)`, väistö pitää 40 m:n katon (`C.evadeLookahead`, myös vownissa liikkeen aikana). **K opitaan pienimmän neliösumman sovituksella unohduksella** (`C.understeerK`, yhtälö `G0·s·u − r = K·u²·r`) vanhan suhde-estimaatin ja |s|, |r| > 0,03 -portin sijaan: 111 m/s:ssa loivan mutkan ohjaus on ~0,02, joten K jäi nollaan ja ohjaus jäi ~5 %:iin tarpeesta (R 5 km → 3,8 m). Portit: tasainen ohjaus, sivuluisto 0, takaluisto < 2°, TCS ≥ 0,9, u > 8, 0,3 ≤ |r|·u ≤ hätäjarrutus; K_TAU 3 s (0,5 s seurasi jokaista heiluntaa), ohjaus alipäästetty 0,15 s, nollaoletus painaa vähän (K_PRIOR_X 3), jotta yksi hidas mutka opettaa. Kiertonopeuden takaisinkytkentä `C.yawGain` 0,3 → 0,6 välillä 60–90 m/s (hidas ohjain heilui ~2 s:n jaksolla); alle 60 m/s ennallaan, koska vastaohjaus on viritetty siihen. Ikkunaketjun suoran raja 0,3 → 0,5 m: 90 m:n lookahead seuraa kohinaista ikkunaa löysemmin (0,33 m) mutta puhdasta linjaa yhtä tarkasti. **Rajoite:** kylmä K (0) ja suoraan 111 m/s:iin, sitten R 2 km → 0,52 m (suoralla K ei opi; nollasta poikkeava oletus-K muuttaisi kaikkien autojen käytöksen → ei). Lokin `plan.steer_k` ja `plan.g0` kertovat pelissä oikeiden autojen K:n.
- 2026-11-23 — **Kohinan silotus (0.3.4 tehtävä 5):** vanha käytäväenergia laski toisen derivaatan kiinteän parametrin suhteen, jolloin vakiosäteinen kaari "kutistui" käytävän sisäreunaan (dev ~0,75 m) ja reunaan leikatut näytteet perivät raakareitin kulmat → kaarevuuspiikit, R 2 km -mutka jarrutti 77 m/s:iin. Uusi energia on **Frenet-linearisoitu** Σ w (κr + d'')² + μ Σ w d² (vakio- ja lineaarinen siirtymä ilmaisia → ei kutistumista; μ-termi pitää linjan reitillä, "span" 50 m), kehyksen normaalit ±8 m:n jänteestä (raakanormaalien kulmat tekivät linearisointivirheen 111 m/s:n rajan kokoiseksi). Monitaso-SOR ei konvergoinut tähän energiaan → **tarkka ratkaisu:** nauha-LDLᵀ primaalissa aktiivijoukossa (enintään 30 ratkaisua, pysyy käytävässä); jyrkissä mutkissa span lyhenee (`sqrt(4c/κ)`), jotta ratkaisuja tarvitaan 1–3. **Korkeus:** `corridorZ` 0,35 m, kertaluku 3 (κz:n muutosnopeus), span 15 m, ankkuri myös z:lle. Korkeuden silotus on estimointia, ei linjavalinta (auto ei aja eri korkeudella), joten uskollisuustermi pitää aidon harjanteen: puhdas 0,97 tavoitteesta. **Rajoite:** kohinainen harjanne voi aliarvioitua jopa ~15 % (20 siemenen huonoin 0,855; 0,8 g -marginaalilla ≈ 0,94 g, alle irtoamisen) ja suoran marginaali on pieni (114 vs. 111 m/s Codexin kohinalla) — tarkistetaan `win_dump`-datalla.
- 2026-11-23 — **Earthin koko reitti (0.3.4 tehtävä 6):** `beamngEarth_api.gpsRoute()` selvitettiin lähteestä (`docs/api-notes.md` 11b): lat/lon ilman z:aa, syväkopio jopa 6 000 pisteestä, koko matka ilman auton projektiota, `routeVersion` reitin vaihdon merkkinä. Siksi **paikallinen `routePlanner.path` pysyy totuutena lähellä** ja Earthin reitti vain jatkaa sitä (`fearless/farroute`, api injektoidaan): `gpsRoute()` vain version vaihtuessa, `toGame` kerran per versio + kehyksen tarkistus, liitos paikallisen pään projektiona (≤ 20 m, suunta ≥ 0,7, ei yli 300 m taaksepäin), jatko siirretään liitoksen sivupoikkeamalla, z jatkaa paikallisen pään kaltevuutta (±8 %). Maali: Earthin `addRest` lisää loppumatkan polun `distToTarget`iin → paikallinen pää > 30 m kohteesta ei ole maali (`window.cut` `opts.open`). Valeautolla 1 km:n paikallinen polku: 110,3 m/s Earthin reitillä vs. 86,4 m/s ilman. **Rajoitteet:** kaukaiset harjanteet näkyvät vasta paikallisessa polussa; jos liitos ei onnistu hetkellä, jolloin pelin uudelleensuunnittelu nollasi `distToTarget`in, se ikkuna pitää paikallista päätä maalina; BACKTRACK-suodatin ilman omaa testiä.
- 2026-11-23 — **0.3.4:n Codex-katselmoinnin korjaukset:** (1, kriittinen) tutkan vika ei enää pudota vahvistettua estettä: viimeisin esteen pysähdys säilyy, ja `scan_failed`-pysähdys mahtuu viimeisen skannatun ulottuman sisään (a = min(emergency, max(limit, v²/(2·(reach − gap − 1)))), `st.stopA` = "kova" pysähdys); (2) ruutuajan arvio = max(1 s:n ylämediaani, 5 viimeisen ruudun ylämediaani) → pysyvä fps-pudotus näkyy 3 ruudussa, yksi nykäys ei; (3) paikallinen pää (`distToTarget` ≤ 30 m) on maali vain, jos se liittyy Earthin reittiin ≤ 50 m ennen sen loppua reittiä pitkin (`join(e, tailS)`) — pelkkä läheisyys ei riitä, ja uudelleensuunnittelun hetkellinen nolla ei tee väärää maalia; (4) liitoksen taaksepäinsuodatin ei enää ohitu: edellisen liitoksen jälkeen ei ehdokasta → `no_join`, edistymä nollautuu uudessa muunnoksessa; (6) nauha-LDLᵀ tarkistaa pivotit → hajoaminen = vanha Laplace-silotus, ei NaN:ia. **Ei korjattu:** (5) kohinaisen harjanteen −15 % (kirjattu rajoite). **Jäännösriski:** samansuuntainen rinnakkaistie ≤ 20 m reitin aivan lopussa uudelleensuunnittelun hetkellä → yksi ikkuna väärällä maalilla (Codex: ei halpaa keinoa).
- 2026-11-23 — **0.3.5:n suunnitelma** (`docs/v0.3.5-grip-plan.md`, Codex-kritiikki: 2 kriittistä, 11 vakavaa, 2 pientä, kaikki käsitelty §10): käytöstä muuttavat vain **pitoraja** (ok/est/c lokeroissa alusta × suunta × nopeusväli, f = min(katto, 0,70 + 0,30c), rajanhaku erillisenä kokeiluna alle 50 m/s:n mutkissa varhaisella keskeytyksellä) ja **pysähtymiskyky `stopA`**, jota oppi ei koskaan nosta mutta jarrujen lämpö (`wd.brakeThermalEfficiency`) ja hidastuvuuden vaje laskevat heti; normaali jarrutusraja ≤ stopA. Polkimien malli (R, P, B vaihteittain) ja hiekan luisto **varjotilassa** (loki, ei ohjausvaikutusta), koska arcaden moottorijarru ja vaihteet sotkevat mallin eikä valeauto mallinna niitä. Positiivinen oppi ja turvaseuranta erillisillä porteilla (sekakosketus → minimi). Vaurio jäädyttää opin. Tuotekysymykset (tahti, tallennus, pelin AI:n oppi, valikko, vaihde) asiakkaalla.
- 2026-11-23 — **0.3.5:n tuotepäätökset (asiakas):** "1 - C, koska tämähän on "Fearless". Voidaan toki myöhemmin viilata jos on liian rohkea. 2 - A, eli tottakai haluan että data tallentuu. […] 3 - Sanoisin että sekin saa opettaa, mutta tässä juuri kiinnostaa nähdä, miten hyvin tämä AI voi ottaa auton hallintaan, niin että sen auton ajaminen on periaatteessa yhtä haastavaa kuin ihmispelaajallekin. 4 - A varmaan riittää. 5 - Kyllä sanoisin että AI ottaa itse vaihteetkin hallintaan, ellei ole automaattiauto" (koko vastaus suunnitelman §9). → rajanhaku rohkea (10 %, ei odotusta, yksi vakio; `stopA` ei nouse koskaan), profiili tallentuu ja laskee oppimisen etenemisen (ajot, km, oman AI:n oppitapahtumat), pelin AI opettaa vain mitatun kyvyn ja lähde kirjataan, valikkoon tila + unohda. **Uusi §3.9: oma AI vaihtaa manuaali- ja sekventiaaliautossa** (realistinen tila ajon ajaksi, `shiftToGearIndex` kuten pelaajan H-vaihteisto, pelin automaattikytkin; automaatti, DCT, CVT, sähköauto ja automaattikytkin pois → arcade; vika → arcade). Periaate: samat hallintalaitteet kuin pelaajalla, ei fysiikkaoikoteitä. Vaihteille ei uutta suunnitelmakritiikkiä (kevyempi prosessi), ne kuuluvat viimeistelyn Codex-katselmointiin.
- 2026-11-23 — **Linjaukset 0.3.6–0.4 (asiakas, kysytty etukäteen):** ohittaminen "Rohkea ohittaja" (ohittaa heti kun tilaa näkyy, ei sokeassa mutkassa eikä harjalla; harvat kolarit sallitaan) · kaista "Koko tie, jos vapaata" (liikennettä näkyvissä → oma kaista) · "Ei sääntöjä" (0.4: punaisia päin, ei rajoituksia, risteävät autot ennustetaan ja väistetään; ajotyylit 4 kpl myöhemmin, tyylin parametrit yhteen paikkaan) · ei neuroverkkoja eikä syvää vahvistusoppimista (residual-RL pois tiekartalta, avoin kysymys oppivasta ajajasta suljettu) · esteet kierretään kuten pelaaja, pysähdys vain kun kierto ei mahdu. Myöhemmin-jonoon: ajotyylit, muut AI-autot fiksummiksi, reittimuisti ja tallennetut radat (kellotus, paluu, ennätykset, vertailu pelaajaan).
- 2026-11-23 — **Pito-opin havainnot (0.3.5 tehtävä 2):** puhdas `fearless/learn` + auton adapteri `fearless_vlearn` (pelin API vain siellä), ei ohjausvaikutusta (nollatesti). Vakaan jakson `a` = alakvartiili (ok on räikkä, mediaanin kohina kertyisi); päättynyt jakso odottaa 0,5 s ja hylätään, jos luisto/törmäys alkaa; katkossieto ≤ 0,1 s vain syille unsteady/combined; aliohjaus = ohjaus kasvaa, kiertonopeus ei seuraa ja < 0,75 tarpeesta (pelkkä 25 %:n poikkeama laukeaisi mutkaan tulossa); kaltevuusportti pitch + roll. Toistoharness: β taka-akselilta (oletus 1,3 m, kun `beta_r` puuttuu; kehon β on hitaassa mutkassa kinemaattinen) ja r `dir`-muutoksesta ≥ 0,1 s (lokin pyöristys). **Havainto:** 22.11. lokeista ei synny sivusteadyjä (vanha oma AI heiluu, pelin AI:lla ei nopeaa mutkanajoa) → suunnitelman §2:n mutka-arvoja ei voitu todentaa; pitkittäiset uskottavia (kiihdytys ~6, jarrutus ~5,5, max 10 m/s², ilmanvastus mukana).
- 2026-11-23 — **Pidon oppi ohjaukseen (0.3.5 tehtävä 3, ba9ef79 · eaf34e3 · a064dd1):** puhdas `fearless/grip` (lokero = {ok, est, c, own, game_ai, loss}, suhde k = a/(μ_peli·g), tiheät taulukot; `stats.bins` poistettu kokorajan takia: täysi 8 alustan profiili 4,9 kt + varaus 1,5 kt < 8 kt). Yksi luisto leikkaa estiä ≤ 20 % (`LOSS_CUT`, alaraja `K_FLOOR` 0,15), koska toistossa yksi kohinainen luisto vei 0,57 → 0,36. Tyhjä profiili = täsmälleen vanha raja (vanhat testit sellaisinaan). `stopCap` (suunnitelman `stopA`; nimi, koska `st.stopA` oli jo esteen pysähdyksen hidastuvuus) = min(base, base·bte, vaje), alaraja 0,5 m/s², palautuu vasta 10 s ilman vajetta ja bte ≥ 0,9, 2 %/s; K-oppi käyttää yhä basea. Uudelleenrakennus: lasku ≥ 1 % heti, nousu > 5 %, alustan vaihto vain tunnetulla alustalla. **atLimit kestosta** (≥ 80 % jakson ajasta rajalla): AND koko jakson yli hylkäsi 3/4 mutkista; nyt valeauto suppenee kattoon 3–4 kierroksessa ilman luistoja. **Testi löysi kolme vikaa** liian suurella estillä: (a) `speed.profile`in kiintopiste värähteli nopeusriippuvalla aLat:lla yli sallitun (31,7 vs. ~28 m/s R 100 m) → bisektio, (b) jatkuva sivuluisto laskettiin kerran → toistetaan 0,5 s:n välein (vain sivu), (c) linjavirheen luisto vaati mutkarajan → myös kysyntä ≥ 0,9 A. Ylileikkaus alle todellisen (0,82 vs. 0,98) hyväksytty turvalliseksi; tehtävän 4 haku nostaa. **Valeauton raja:** brakeMax 7 ei alita vajekynnystä (0,8 · 7,46), joten vaje testataan 5:llä ja 7:llä "pysähtyy ilman kosketusta".
- 2026-11-23 — **Rajanhaku (0.3.5 tehtävä 4, d1df26b · 0927272):** vain sivusuunta hakee (jarru/kiihdytys vain ok:lla → stopCap ennallaan), lokerot 1–3 (< 50 m/s), c = 1, katto 1,00, käytävässä ≥ 1 m. Ajonaikainen hakutila (`G.newProbeRun`: pre, lossT, probeT, step), ei profiiliin; edellisen ajon kesken jäänyt haku tunnistetaan (c 1 ja est > ok → pre = max(ok, est/1,1)). Kynnys **a_med ≥ 0,93**·ajettu raja (0,97 ei täyty koskaan valeautolla: nopeussilmukka ~2,5 % alle suunnitelman), askel rajattu ajettuun interpoloituun rajaan. probeOk hyväksyy myös `lim = none` kun kysyntä ≥ 0,9 (rakennus kesken mutkan). **Keskeytys tuli 40 m/s:ssa liian myöhään** (0,5 m: linja 2–2,5 m, 4–6 luistoa) → **palautus**: kaasu 0 + kevyt jarru 0,1 keskeytyksen ja line/yaw-luiston jälkeen (pelkkä nosto ~0,85 m/s² ei riitä; 0,3–0,45 huonompi), yleinen laukaisu hakumutkassa vain nostaa; uusi keskeytysmerkki **sat** (linja kasvaa ≥ 0,2 m ja u·r > 3 % alle kysynnän = renkaan saturaatio, erottaa R70:n tasaisen 0,5 m:n seurantavirheen); **askel puolittuu** lokeron joka keskeytyksestä/luistosta (10 → 5 → 2,5 %, ajon sisäinen); `LIMIT_RISE_LAT` 0,02 (5 %:n hystereesi esti puolitetun askeleen rakennuksen). DoD-luisto episodeina (keskeytys + sen mutkan luistot 3 s) ≤ 1/lokero/60 s ja linja < 1,5 m: viidellä skaalalla 0,8–1,2 kaikki episodit yksittäisiä keskeytyksiä, linja ≤ 0,88 m, ei luistoja, est 0,91–0,97 · todellinen. "est K_MAX" -testi lokerolle 3: ajettu raja f(c)·est ≤ 1,05·todellinen (jarru säästää toistoluiston, yksi LOSS_CUT jättää 1,04). **Pelitestissä seurattava:** väärät `probe_abort why = sat` mutkan alussa (u·r viivästyy).
- 2026-11-23 — **Ohjaus talteen ja varjomalli (0.3.5 tehtävä 5, ecdf108 · 4422e22):** profiilin `steer = {g0, k = {[surf] = {k, s}}}` (schema 1); **G0 yksi koko autolle** (geometria ei riipu alustasta), K alustoittain, kirjoitus vain oma AI eikä jäätynyt. Lataus: K lähtöalustan merkinnästä (ennen alustan tietoa suurin s; vaihto kerran ennen ensimmäistä K-näytettä), prior **K_LOAD_X 190 m/s³** = K_TAU 3 s steady-näytteitä tyypillisessä mutkassa (u 60, aLat 4; heikompi 60 nosti hitaalla ohjauksella K:ta 70 %). K-testi R 2 km 111 m/s ladatulla K:lla 0,10 m; väärä K 3× → ±20 % 6,1 s:ssa, 0,3× 3,2 s:ssa. Varjomalli `fearless/shadow` vain ajolle (ei profiiliin), vain oma AI: **R ja B samassa painotetussa PNS:ssä** kaasu pois -ikkunoista (−a = r0 + cd·v² + B·jarru; oma AI vapaarullaa harvoin), P(v) 5 m/s lokeroin, 0,5 s ikkunat, τ 60 s; valeautolla R ≤ 2,1 %, B ≤ 0,1 %, P ≤ 1,0 %, polkimet identtiset. Loki: plan `gear`/`ffT`/`ffB`/`mT`/`mB`, tapahtumat `tcs` (jakso ≥ 0,1 s) ja `pedal_model` (ajon lopussa).

- 2026-11-23 — **Vaihteet (0.3.5 tehtävä 6, 4210425 · 98f157b · 6c):** puhdas `fearless/gear` + auton VM:n `vgear` (lukee pelin, `shiftToGearIndex`, sekventiaali ±1). Oma AI vain manual/sequential + autoClutch (`settings.getValue`); muut, sähköauto ja ilman autoClutchia → arcade, loki `gear_mode`. Vika (vaihto ei 1,5 s:ssa, `engineRunning` 0, rpm > 1,03·maxRPM 0,2 s) → arcade ajon loppuun, `gear_fallback`. **Vaihtoesto mutkassa sivukäyttö > 0,5 (suunnitelman 0,8 kiristetty):** 0,8:lla R 60 -mutkassa tuli alas–ylös-pari käyttöasteella ~0,6, ja vaihto katkaisee vedon 0,3 s; mutkaan voidaan tulla vaihdetta liian ylhäällä (hyväksytty). Ylikierrossuoja (0,97·maxRPM) vaihtaa aina. Lähtövaihde opitaan `profile.gear.launch[surf] = {g, n}` (TCS-osuus > 0,5 → +1, < 0,1 → −1). Valeautolla 0→50 m/s 18,9 s vs. kiinteä 0,9·maxRPM 19,6 s; hiekalla TCS-osuus 1:llä 0,13, 2:lla 0. Vaihdon aikana nopeussäätimen I jäädytetään ja TCS-kerroin pidetään; learn hylkää vaihdon näytteet (oli jo). `C.gate` pidetään myös realisticissa (vain jarrun vapautus ja käsijarru seisovalle).
- 2026-11-23 — **0.3.5 katselmoinnin korjaukset (249340d):** pysähdyksen talletettu `stopA` rajataan nykyiseen pysähtymiskykyyn (profiili ja profiilin lopun käsky), sekventiaalin monivaiheinen alasvaihto tarkistaa portit (`GEAR.gated`: hätäjarrutus, sivukäyttö, TCS) ennen jokaista askelta ja peruu loput portin ollessa kiinni, ja liikkeessä vapaalla → arcade (`gear_fallback` `neutral`), koska vapaalla kierrokset eivät kerro vaihdetta nopeudelle.
- 2026-11-23 — **0.3.6 ajolinjan suunnitelma** (`docs/v0.3.6-line-plan.md`, Codex-kritiikki 1 kierros §10): koko tien leveys samalla tarkalla käytäväratkaisijalla näytekohtaisin rajoin (pienin kaarevuus, pitkä span), esteet käytävän rajoitteina eikä erillisenä manööverinä (puoli pienimmällä ajoajalla, opittu pito, peräkkäiset ja ≤ 40 m:n pitkät esteet). Codexin jälkeen: ajopolku validoidaan ennen käyttöönottoa ja hylätty ratkaisu jättää edellisen validoidun polun; toteutettavuus = nopeus ≤ taaksepäin laskettu jarrutusverho (`stopA`); ratkaisija alkaa käyvästä pisteestä, tyhjä väli = hylkäys, ei koskaan rajoittamatonta silotusta esteen kohdalla; päätöstila jatkuu pysähtyneenä 3 s; ei kaarevuuden myötäkytkentää pursuitiin, marginaali pyyhkäistystä poikkeamasta; leveyden alkuperä säilyy ja koettelematon maa ei levennä; päätöksen ratkaisut paikallisia (≤ 400 m); pientareen kaistale kattaa pyyhkäisyn ja pito μ 0,55 koko kierrolle; 0.3.3:n sitoutumiskoneisto säilyy, kunnes uusi on vihreä. Valikkoon *Driving line: full road / road centre* (tekninen kytkin).
- 2026-11-23 — **0.3.6 alatehtävä 8.1: ajolinjan valinta koko tien leveydeltä** (osat A, A2, B):
  - **Kaksivaiheinen ratkaisu:** vaihe 1 = 0.3.5:n keskilinjapolku bitilleen ennallaan; vaihe 2 valitsee linjan näytekohtaisten rajojen sisältä (`fearless/line` käytävä). Epäonnistunut valinta → vaiheen 1 polku ja `line`-tapahtuma `solve_fail`.
  - **Ankkuri = edellinen ikkuna `st.win`** 8.1:ssä; ajetun polun validointi ankkurina 8.4:ssä.
  - **Kohdefunktio (päätös 20):** offset-kaarevuuden linearisointi + uudelleenpainotetut kierrokset, joista valitaan jarrutus-/kiihdytysverhon kierrosaikaproksin paras. Ankkuroidun ehdokkaan 0 korjaus: ehdokas 0 (edellinen linja + vaiheen 1 linja) teki mutkan untilS:ään ja voitti suoralla tasapelin → auto hidasti 111 → 94 m/s; ankkuroituna `bestT = huge` (kierros 1 on lähtötaso). Verhoproksi T −1,7 %.
  - **Ankkurikorjaukset (kapula 2):** `anchorFor` antaa `fromS` (takaakselin s) → BACK-pisteen takana rajojen ulkopuolinen näyte ei hylkää ankkuria; ankkuroitua näytettä ei leikata rajoihin (≤ ANCHOR_REACH yli), rajat levenevät siihen ja kapenevat `ANCHOR_TAPER` = 20 m:n matkalla. Ilman näitä full oli 8,1 % keskilinjaa hitaampi (58,67 vs 54,28 s).
  - **Leveys:** ikkunan täyttämä leveys `hwGiven = false` (litteässä taulukossa negatiivinen hw) → linja keskellä, `line`-tapahtuma `hw_missing` / `restored`; johtava täyttö (route[1] ennen ensimmäistä leveyttä) lasketaan annetuksi. `window.cut`in katkaisupiste merkitään nyt oikein täytetyksi (`cond and false or nil` antoi aina nil).
  - **Valikko "Line choice: full road / road centre"** tulee voimaan seuraavasta ajosta.
  - **Rajanhaku ei koettele mutkia full-linjalla** (`roadMargin` ≈ 0,6 m < `PROBE_MARGIN` 1,0 m): hyväksytty 8.1:ssä (oppi pelin AI:lta ja keskilinjatilasta), korjaus 8.3:ssa, README-rajoite 8.6:ssa.
  - **Mitatut luvut:** huippukaarevuus linja/keskilinja 30° 0,548 · 45° 0,735 · 90° 0,995; mutkainen kmax 0,914×; rakennus kylmä ~12,5–12,9 ms, lämmin ~5,7 ms; nopeus μ 1 52,73 vs 54,28 s (2,9 %), μ 0,55 70,17 vs 72,10 s (2,7 %); seuranta suurin pyyhkäisy 0,515 m (R 30, μ 1) > 0,3 m → 8.2 tarvitaan; `line.TRACK` = {|κ| ≤ 0,002: 0,35 · ≤ 0,005: 0,4 · ≤ 0,012: 0,45 · muu: 0,55} (mitattu + ~0,05 m).
  - **Seniorin päätökset (kapula 2):** (1) 5 %:n tavoite ei täyty, hyväksytään 2,9 / 2,7 %; testi väittää full ≤ centre, kulmat ≤ hw + 0,1 m, ei vahtia, ja tulostaa hyödyn. Syy: pienimmän kaarevuuden perheen linja laskee huippukaarevuutta jyrkissä mutkissa vain vähän; 8.2:n seurannan korjaus kaventaa `TRACK`ia → leveämpi käytävä → hyöty mitataan uudelleen 8.2:ssa; huipun minimointi (suurimman säteen linja) jatkokehitykseen (README-rajoite 8.6). (2) Ankkuri saa olla ≤ ANCHOR_REACH rajojen ulkopuolella, kavennus 20 m:llä (raja sisältää `EDGE_MARGIN` 0,4 m). (3) Ensimmäinen ikkuna ei ala auton kohdalta (lähtöpoikkeama ≤ 0,76 m) → 8.2 ankkuroi sen auton sivupaikkaan. (4) TRACK 0,35–0,55 m hyväksytään; 8.2 tarvitaan.
  - **Vaihteiston sivulöydös:** full-linjalla sivukäyttö piti ylösvaihdon UP_CAPiin asti, ja vaihdon kytkeytymisruudun vanhan vaihteen rpm laukaisi ylikierrossuojan portaittain 3→4→5→6 samassa nopeudessa. `fearless/gear`: HOLD_S:n sisällä rpm, joka ylittää `STALE_SHARE` 1,1 × nopeuden rpm:n vaihteella, ohitetaan eikä opita.
- 2026-11-23 — **0.3.6 alatehtävä 8.2: seurannan korjaus** (8.1:n 0,515 m → 0,090 m):
  - **Juurisyy:** takaakseli luistaa mutkassa ulospäin (β 2,4° R 30:ssä valeautolla), joten auton suunnasta mitattu pure pursuit pyytää 2β/d liian vähän kaarevuutta (−30 %) ja auto asettuu ~0,2 m linjan ulkopuolelle. **Seniorin päätös (poikkeama §10.5:n sanamuodosta):** pääkorjaus on **luistokorjattu pure pursuit** (`C.pursuit` `car.beta`: kaari alkaa takaakselin kulkusuunnasta, β ≤ 4°) — ei kaarevuuden myötäkytkentää, vaan mittausharhan poisto; lisäksi pieni `C.trackCorrection` = −(w²/v²)·e − (2ζw/v)·ψ (w 0,8 rad/s, ζ 0,8; virheet rajattu 0,6 m / 0,1 rad, tulos ±0,01 1/m), nolla nollavirheellä. Vahvistuksen pyyhkäisy w 0 / 0,5 / 0,8 / 1,0 / 1,2 / 1,6 / 2,0 → 0,094 / 0,081 / 0,079 / 0,111 / 0,160 / 0,206 / 0,316 m (jäykempi kiikkuu pursuitin oman silmukan kanssa). Molemmat häivytetään 55 → 75 m/s (`C.trackFade`): ilman sitä K-testi (R 2 km 111 m/s) kiikkui. Kaikissa tiloissa (full, centre, väistö); vastaohjauksen sekoitus ennallaan.
  - **Suuntavirhe interpoloidusta tangentista** (`P.pointAt`), ei `P.project`in segmentin suunnasta: se porrastuu ds/R näytteittäin, ja vaimennustermi teki siitä ±3 %:n kCmd-väreen (R 170 38 m/s:ssa) → rajapalautuksen kysyntäosuus välkkyi RECOVER_DEMAND 0,9:n yli ja nosto loppui 0,07 s:ssa.
  - **Lähtöankkuri** (`startAnchor`): ensimmäisen ikkunan ankkuri = aloituksen keskilinjapolku siirrettynä takaakselin kohdalle, siirto häivyttyy puolikosinina ankkurin pituudella, fromS = untilS (rajojen ulkopuolinen näyte ei hylkää valintaa). Raakareitin siirto hylättiin (kohinaisella 6 km:n suoralla linja jatkoi viimeisen jänteen suuntaan 1,9 m sivuun).
  - **`line.TRACK` = yksi rivi 0,2 m** (lattia; mitattu luokittain 0,09 / 0,09 / 0,07 / 0,08 / 0,07 m, alku 0,09 m). **Ajonaikainen kasvu:** `line.trackSample/trackP95` (10 Hz, 20 s, p95 |lat_err|, vain full-linjalla ilman väistöä ja luistoa, nollaus ajon alussa) → `bounds` `trackMin`, `plan.track` = tehollinen.
  - **Nopeusero:** μ 1 52,43 vs 53,97 s (2,8 %), μ 0,55 69,73 vs 72,10 s (3,3 %); myös keskilinja nopeutui (54,28 → 53,97 s). Ikkunan rakennus full kylmä 4,6–5,4 ms, lämmin 2,0 ms (max 7,9), ennallaan.
  - **Grip drive -palautustesti centre-tilaan:** full-linjalla auto pysyy linjalla (lat_err −0,02 m eikä +0,19 m), joten kysyntä alkaa 0,924:stä ja nosto kestää 0,28 s (< 0,3 s) — palautus toimii oikein, testi mittaa keskilinjan palautusta. Palautuksen loppuehdon hystereesi ei tarpeen nyt; pelitestissä seurataan (`probe_abort`/palautuksen kesto).
  - **Ohut marginaali:** vastaohjaustesti "catches its tail" β 17,6° < 18° (HEAD 17,1°), deterministinen.
- 2026-11-23 — **0.3.6 alatehtävä 8.3: reunan varmistus** (c76d3b7 osa A, 7d57334 osa B):
  - **Puhdas moduuli `fearless/edge`:** näytteet 5 m:n välein, 5 sädettä (keskikohta, puoliväli ja reunapiste = `min(hwE, HW_MAX) − EDGE_MARGIN` kummallakin puolella), reunapisteen poikkeama keskikohdan–puolivälin suoran jatkeesta > `EDGE_DZ` 0,12 m → `ditch`/`kerb`, porras pituussuunnassa > 0,08 m → `step`, ei maata → `no_ground`. Kallistus 6 % ja kupera 2 % eivät hylkäänny. **Muisti = pistetietueet ulkonormaalin kera 10 m:n hajautussoluissa** (ei 5 m:n ruudukkoa: väärät osumat vinoilla teillä ja puolten vaihto ajosuunnan mukaan); `bad` voittaa, pyyhkäisy 10 m säteellä samaan reunaan. `sideLimits` → koettelematon tai `bad` = `CENTRE`.
  - **Koetin vobstaclessa** esteiden solu- ja maastokoettimien jälkeen, `min(40, jäljellä)` sädettä/ruutu; kattavuus 40 m/s:ssa p50 271 m auton edessä.
  - **Aloituskoetin 400 m** (`START_REACH`, 405 sädettä kerran ennen ensimmäistä ikkunaa) — poikkeama seniorin 200 m:stä: mutkan linja riippuu rajoista mutkan jälkeen; 200 m:n koettelematon häntä taivutti vastaohjaustestin mutkan ulostuloa (β 18,0°). Samalla ensimmäinen kattavuuden uudelleenrakennus vasta ~300 m:ssä, ei lähdössä.
  - **Uudelleenrakennus:** uusi `bad`-puoli tai kattavuus kasvanut ≥ 25 m, kun rakennuksen kattavuus auton edessä < 100 m, ≤ 2 Hz. **Nopeusprofiilin jatkuvuus:** uudelleenrakennettu profiili alkaa vanhan suunnitelman nopeudesta takaakselilla (ei auton nopeudesta, joka kiihdytyksessä jää jälkeen), ellei vanha suunnitelma ole > 1 m/s auton alla. Ilman sitä `test_vown` (reach-raja) ja vastaohjaustesti hajosivat.
  - **Sekakosketus:** vain tunnetut, eri luokan materiaalit ja |dev| > 0,6 · raja → sen puolen marginaali +0,3 m (max 1,2, kerran 2 s:ssa) ja kohta `bad` (`mixed`).
  - **Reunavahti:** kaksi erillistä kulman ylitystä annetun hw:n yli 10 s:ssa full-linjalla → centre ajon loppuun, `line` `edge_unclear` + ilmoitus. Poikkeama: liian leveä `radius` ei laukaise vahtia (linja pysyy hw:n sisällä rakenteellisesti); sen tapauksen kattaa sekakosketus. Testi heittää auton sivulle.
  - **Rajanhaku full-linjalla:** `roadMargin` mittaa mutkan ulkopuolen; ulkoraja kavennetaan `PROBE_MARGIN − EDGE_MARGIN + 0,05` = 0,65 m, kun haku voi käynnistyä (vlearn + profiili + cap 1,00 + ei jäädytetty; lokeroiden suppenemista ei tarkisteta). Testissä haku käynnistyy mutkassa (4 hakua, ei ulosajoa).
  - **Luvut:** nopeusero μ 1 52,47 vs 53,97 s (2,8 %), μ 0,55 69,67 vs 72,10 s (3,4 %); seuranta 0,090 m; `path_ms` p50 ~1,8 ms, max 11,7 ms; hylätty kohta ankkurin sisällä 0 kertaa testeissä.
- 2026-11-24 — **0.3.6 alatehtävä 8.4: esteet ajolinjan rajoitteina** (04212a1 A, 2064599 B, 6b1c1d5 C1, 7d29507 C2a, a3ef01e + 51ea688 C2b):
  - **Puhdas moduuli `fearless/cons`:** rajoite = jalanjälki maailmankoord. + ohituspuoli; `apply` leikkaa rajat vaikutusvälillä ja leventää väistökäytävän tien levyiseksi (myös centre-tilassa ja koettelemattomalla reunalla: ratkaistu linja maastokoetaan) päätöshetken auton kohdalta (`c.from`) vaikutusvälin + `rampReach` max(40, 2,5 s·v) loppuun, taper käytävän ulkopuolella. `validate` (auton suorakulmio ≤ 1 m välein: väli ≥ MARGIN − 0,1, kulmat ≤ hw + 0,1), `feasible` (taaksepäin jarrutusverho `stopA`:lla, REACT 0,25 s, **ankkuroidulla** ratkaisulla), `passTime`, `localPts` (400 m).
  - **Validoitu ajopolku:** ankkuri `st.path`iin; rajoitteiden kanssa jokainen ikkuna validoidaan, hylätty → `keep` (vanha polku jatkuu), ei koskaan rajoittamatonta silotusta. Maastokoe kattaa kaikki kohdat, joissa linja on normaalirajojen ulkopuolella (`probeCovers`).
  - **Päätös:** ehdokas per ruutu (`FRAME_SOLVES` 1), järjestys tie ennen piennarta, sitten ajoaika; uusinta 10 Hz myös hylätylle id:lle (solukartan syyt lopullisia), `DECIDE_HOLD` 3 s, ankkuri päättyy 1 s ennen ensimmäistä leikkausta (`DECIDE_FREE_S`; muuten 52 m/s:ssa ankkuri peitti leikkauksen). **Viimeinen keino:** kun pysähdys ei mahdu, geometrisesti validi kierto hyväksytään `speed`-hylkäyksestä huolimatta, jarrutus `stopA`:lla, loki `last_resort`. Monta rajoitetta samassa ratkaisussa; ohitettu rajoite jää **paluuvaiheeseen** (käytävä ilman leikkausta, kunnes polku on rajojen sisällä: `returned`) — ilman sitä polku taittui auton alla 2,6 m.
  - **Ratkaisijan vika (C1):** `path.warmSides` kopioi edellisen ratkaisun aktiivisen puolen väärään rajaan (S-mutka, suppenematon ratkaisu) → `WARM_TOL` 0,15 m.
  - **Luvut:** #1 alin nopeus kierrossa 29,8 m/s (0.3.3: 27,9), ajo 20,9 s (20,3); mutkan sisäreunan tolppa 7,42 s (0.3.3: 8,58); myöhäinen tolppa 52 m/s / 80 m → kierto 44,8 m/s, väli 0,17 m. Päätösruutu 5–11 ms, uusintaratkaisu pysähtyneenä 15–18 ms (rajoite).
  - **Muutetut väitteet** (vain 0.3.3:n manööverin muoto, ei turva): paluu keskelle → `onPathAtGoal`, #6 ≥ 5 ikkunaa, #6b `keep`, #8a/#8b "pysähtyy tai kiertää", #11/#11b ei järjestysvaatimusta. 0.3.3:n `evade.plan/line/stitch` poistettu (evade 528 → 248 r.).
- 2026-11-24 — **0.3.6 alatehtävä 8.5: pitkät esteet** (0851530 A, f95367f B):
  - **Portaittainen pituuskoetin** (`probe`, `extend = true`): `LONG_STEP` 8 m, `LONG_MAX` 40 m, sivualue `LONG_SIDE` 3,5 m runin ympäriltä, yksi kierros per askel, oma jäädytetty kehys per askel (jänne ≤ 8 m + 3 m). Tuntematon = varattu; varatut solut sivualueen reunaan asti → puoli **rajaton** (ei koskaan ohitusta siltä puolelta, `unbounded` lopullinen). Askeleet vain ikkunan sisällä (jatkuu yli → long). Kustannus 120 sädettä/ruutu: 20 m 29–30 ruutua (0,5 s), 40 m 38 ruutua (tolppa 15).
  - **Mutkan "long"-tolppa (juurisyy):** etusäde a→m ja takasäde b→o olivat mutkassa eri sivupaikoilla (R 30: 25 cm) → ohuen tolpan reunasolu sai vain etuosuman. Korjaus: takasäde etusäteen jänteellä (säteiden määrä ennallaan). R 30 -tolppa 42/42 long → 0/42.
  - **Välit unionista** (solu varattu millä tahansa askeleella) → väli valitaan kapeimman kohdan mukaan (rajoite: linja ei näkyvästi seuraa levenevää estettä). Jalanjälki = nelikulmio per askel; `cons.apply` leikkaa kunkin nelikulmion omalla välillään.
  - **Vika A:ssa:** runin lo/hi askelten leveimmästä välistä yhdisti kaiteen ja rekan → rekka 35 m long; nyt runin oma unioni (`oLo/oHi`).
  - **Muutetut väitteet:** #4 (12 m laatikko) pysähdys → mitataan ja kierretään (vanha syy oli `EXT_MAX` 5 m; pysähdystapaus siirtyi (m):ään); (d):n vaiheketju sallii `keep:probe` sitoutumisen jälkeen (EVSEED 6: koko ikkunan uusinta jäi maastokokeen ulkopuolelle → validoitu paikallinen ratkaisu jatkuu, turvallinen). Lokissa `start.len` = esteen pituus, vanha arvo `span`.
  - **Luvut (l):** päätösruutu 4,1–4,7 ms, start-ruutu 15,8–21,9 ms (koko ikkunan uusinta; rajoite kuten 8.4:n 15–18 ms). Mutkassa R < ~60 m kaareva pitkä este → long (pysähdys).
- 2026-11-24 — **0.3.6 alatehtävä 8.6: viimeistely ja Codex-katselmointi** (e340e8d versio + README, 8f4ce04, 2c6533b, ed8dc8b, 9fec4b7):
  - **Codex (koko 0.3.6, high): 1 kriittinen + 3 vakavaa** (`docs/briefs/v0.3.6-review-findings.md`). (1) `probeCovers` vertasi vain pituussuunnassa → koeteltu linja tallennetaan (`rec.probeLine`), rajojen ulkopuolisen osuuden on oltava 0,3 m:n (`PROBE_REUSE`) sisällä siitä, muuten `keep`. (2) Pientareen jarrutusverho käytti tien `stopA`:ta → `CN.stopOf` (`popts.stopMax` = `shoulderStop`, μ ≤ 0,55) päätöksessä, validoinnissa, `brakeNeed`issä ja `aNeed`issä; uusinnan jälkeen myös `hard`-haaran viimeinen keino pientareella (9fec4b7). (3) `consWindow` ei päivittänyt `aNeed`iä → `EVR.retarget` jokaisessa hyväksynnässä (nousee, ei laske, ≤ katto). (4) Kapeneva pitkä este luokittui lyhyeksi → ohi menevä askel tai naapurin loppu ei päätä solua, vapaus vain varmistetusta vapaasta lähtöpisteestä (`vf`), `prevE`/`endsBeside` pois.
  - **Uusinta (Codex, vain korjausdiffi):** 1 ja 4 suljettu, ei uusia regressioita; 2:n `hard`-haara korjattu (ilman omaa testiä: skenaario monimutkainen, muutos 6 riviä, vanhat testit vihreinä); **3:n jäännös hyväksytty rajoitteeksi** (seniorin päätös, kevyt prosessi): `pastS1`:n jälkeen `aNeed` ei vaikuta, joten lyhentyvä ikkuna esteen jälkeen → nopeussäädin jarruttaa jälkikäteen (≤ `stopCap`); ikkunan loppu on suunnitteluhorisontti eikä este. README-rajoite.
  - **Muutetut väitteet:** `test_vown_evade` #2 ja #4 hyväksyvät `keep` (syy `probe`) paluussa: koko ikkunan uusinta poikkesi koetellusta paikallisratkaisusta 2,4 m rajojen ulkopuolella → koeteltu linja ajetaan loppuun (turvasuunta).
  - **PC-synkka ei onnistunut** (`timeout 60`, exit 124, PC ei vastaa) → asiakas ajaa `tools/sync_mod.sh` ennen testiä.
- 2026-11-24 — **0.3.7 autoprofiloinnin suunnitelma** (`docs/v0.3.7-profiling-plan.md`, Codex-kritiikki
  0 kriittistä / 10 vakavaa, kaikki mukaan §10): jokainen testiliike on oma ajonsa ja GE:n
  `profiler`-sessio korjaa ja siirtää auton lähtöpaikalle ajojen välissä (ei resetin yli säilyvää
  ajoa eikä tunnistetta — Codexin yksinkertaisempi rakenne). Tulokset `grip.apply`n lajeina
  `limit` (c = 1, vain kelpaavasta mittauksesta: tasainen ramppi, puhdas suunta, yksi alusta, ei
  säätimen väliintuloa) ja `floor` (vain ok) lähteellä `profile`; K_MAX-leikkaus; `stopA` ei
  nouse. M2 kahdessa vaiheessa (M2a mittaa jarrutuksen, M2b mitoitetaan siitä + varat), jalanjäljet
  simuloidaan ohjelmasta. Ei uusia tuotekysymyksiä (v0.3 §6/§11 + Fearless-linja).
- 2026-11-24 — **0.3.7 alatehtävä 9.1: `maneuver` puhtaana + grip-lajit** (Lua 910/910):
  `grip.apply` hyväksyy `limit`/`floor`in vain lähteeltä `profile` ja päinvastoin (profile-lähteen
  steady/loss ohitetaan: sama tapahtuma ei laske kahdesti); `limit`in est pyöristetään alaspäin, jotta
  `f·est·μ·g ≤ 0,97·a_pre` pätee (ehto pätee vain kun ok ≤ 0,97·a_pre); mitattu tulos sulkee lokeron
  avoimen haun. `vlearn` lähettää profile-havainnot mutta ei sovella niitä (ei `recordSteer`, probe,
  shadow). `maneuver`: M3:n saturaatio = a_y ei nouse > 0,1 m/s² 0,5 s:ssa ohjauksen kasvaessa
  (takapään luisto vapautettu); transientti 0,25 s:n paloista; `limit`in a_ok vain alkua edeltävistä,
  `floor`in myös luistottomista jälkeisistä; lukkoehto vain M3:lle; M1:n K = mediaani
  (G0·s/κ − 1)/u² (a_lat ≥ 0,3), G0-tarkistus a_lat ≤ 2; M2b:n `aMeasured` = jarrutusvälin
  alakvartiili. Rajoite: footprint olettaa täsmällisen seurannan (vain `margin` + M3:n 10 m vara).
  9.2:lle: `vlearn` ei vielä laske profile-lähteen loss-tapahtumia vprofilelle; `profiled.at`
  kokonaislukuna (os.time).
- 2026-11-24 — **0.3.7 alatehtävä 9.2: `vprofile` + `vown`-kytkentä** (e658f2b, f3b767e; Lua 928/928):
  `vprofile` ajaa yhden liikkeen `vown`illa (`opts.maneuver` = joka ruutu päivitettävä tavoite, `opts.g0` ohittaa
  paikallaan-kalibroinnin); `vown`issa vain `st.man`-suojatut kytkennät (opitut lat/accel-rajat 100 m/s², jarru = stopCap,
  keskilinja, vain β-hallinnanmenetys, polun pää ei pysäköi, M3:n kierrospolun projektio jatkaa auton paikasta, liikkeen
  polku ilman silotusta). `vlearn.now` antaa ruudun loss-merkin. `maneuver.footprint` ohjaus oikealle + (pelin
  `steering_input`; 9.1:ssä peilikuva). Liikkeen hidastuksen ramppi `min(aBrake, stopCap)` (`DEC_MIN` 0,5 m/s).
  `limit` leikkaa myös a_ok:n 0,97·a_pre:hen (§10.4:n invariantti piti vain kun a_ok < a_pre). Valeauto: M3 a_pre ±0,5 %
  auton todellisesta sivupidosta; soralla a_pre/g −5,7 % materiaalin μ:stä, koska valeauton sivukatto jättää vetovoiman,
  vierintävastuksen ja rampin osuuden → testi: ±5 % auton todellisesta katosta + ±7 % μ:stä. M1 G0 +1,7 %. DoD4 r 86:lla:
  r 40:llä raja (20,2 m/s) osuu 1. vaihteen ylikierrosrajaan → M3:n lähtövaihde 9.4:ään (§3.8). M2a/M2b pysähtyvät
  113–127 m (raja 140) 24/60/68 fps. `AREA_SLACK` 5 m (M1 on avoin ohjaus). `vgear`in lähtöoppi saa oppia
  profiloinnissa (oikeaa ajodataa). 9.4:lle: `profile.profiled`, M3:n lähtövaihde; tulokset `fearless_vprofile.result()`,
  viesti `maneuver` {move, why, void, gate, n, steer, brakeA}, void-viesti jokaisesta keskeytyneestä liikkeestä.
- 2026-11-24 — **0.3.7 alatehtävä 9.3: GE `profiler`-sessio** (4aee4aa, dbf0152, 6939827 + testit; Lua 950/950):
  paluu = `spawn.safeTeleport(..., true …)` (korjaa + siirtää + maahan, 1 `onReset`; pelin "Repair here"), GE vapauttaa
  PARKED-ajon ja siirtää 2 ruutua myöhemmin (1 ruudulla reset ehti ennen vapautusta → `stopped reset`). GE:n
  `castRayStatic(o, d, len)` → etäisyys; puuttuu → kieltäytyminen `no_raycast`. Resetin lähteetön käsijarru ei luovuta
  seuraavaa ajoa (uusi `start` ottaa sen perustasoon), `vdrive` ennallaan. Prioriarvot autolta (`vdrive.priors` →
  viesti `priors`). Tilan tarkistus puhtaana `common/fearless/room.lua` (2 m:n segmenttisäteet 0,25 m limityksellä,
  koska segmentti kiinteän sisältä ei osu; kaltevuusvirheen jälkeen vaakasäteet vielä yhden ruudun → este vs. rinne;
  tasaisella kentällä ~37 k sädettä / 123 ruutua). `main`issa `RUN_DRIVERS` (profile ei kelpaa `setDriver`ille),
  profile-ajolle ei reitti-ikkunaa eikä pelin AI:n saapumista; `toggle` pysäyttää session ensin. `area`/`stuck`/`crash`
  jättää auton PARKED-tilaan. Osittaiset tulokset: main tallentaa jokaisen ajon profiilin jo nyt. 9.4:lle: valikko,
  §3.9-ilmoitukset (pysäytyskoodit `profiler.state().reason`), `profiled`, loki §4, M3:n lähtövaihde.
- 2026-11-24 — **0.3.7 alatehtävä 9.4: integraatio** (67441fd, 6c6779c; Lua 960/960): tekstit puhtaassa
  `pnotice.lua`ssa; "lateral limit g" = est·priors.mu sivulokerosta, jossa suurin c (tasan: pienin nopeus); leimaan `mu`,
  jotta tilarivi ja valmis-ilmoitus näyttävät saman g:n. Leima vain, kun ≥ 1 liike päättyi ei-void; `profiles.save`
  säilyttää välimuistin uudemman leiman (myöhäinen `profile`-viesti `stop()`in jälkeen ei pyyhi). Main: `runNotice`
  hiljentää kaikki ajon ilmoitukset profile-ajolla, `refuse(..., quiet)` auton `refused`ille ja `no_ack`ille. M3:n
  lähtövaihde: alin vaihde, jonka ylikierrosnopeus ≥ 1,1·√(μ·g·r); k (rpm / (m/s·välitys)) edellisestä omasta ajosta
  (`vgear.kSeen`, auton VM säilyttää resetin yli; ilman sitä oletuslähtö); lähtövaihteella vain `launch`- ja
  `overrev`-vaihdot (ramppi yhdellä vaihteella). Tokenprotokollaa ei ole → ei `return_ack`/`return_reset`/`pb_skip`;
  näytteen `mv` = `vprofile.plan()` `man`/`man_phase`, `ret` ei koske. GE:n `steer_check`-tapahtumalla on `g0_prior`
  (auton samanniminen viesti vain epäonnistuneesta tarkistuksesta).

- 2026-11-24 — **0.3.7 viimeistely 9.5: Codex-katselmointi ja korjaukset** (41408f2 versio, d5d3837 README, bef1110,
  f12b23a; Lua 965/965): (1) mitattu `limit` laskee myös vanhan korkeamman `ok`:n (kuten luisto ajossa) → §10.4:n
  `est·μ·g ≤ 0,97·a_pre` pätee myös opitulla profiililla (9.1:n "ok säilyy" kumottu). (2) Liike alkaa vain tarkistetusta
  lähtöasennosta (2 m vaaka, 2 m korkeus, 10° suunta, alle 1 m/s), muuten `moved` — tilan tarkistuksen aikana ajoa ei ole,
  joten reset ei keskeytä muuten. (3) M1 on avoin ohjaus, jonka rata riippuu auton todellisesta G0:sta (mitataan vasta
  liikkeen alussa, oletus lock/15 on arvaus): tila tarkistetaan G0-portailla 0,75–1,25 × prior (askel 0,05, yhtenäinen
  väli priorista), plan saa `g0Min`/`g0Max`, vprofile ohittaa M1:n (`g0_low`) välin ulkopuolella. Uusinta näytti, että
  kahden radan tarkistus (0,75 ja 1,0) ei kata välissä olevia → portaat; portaiden välit hyväksytty rajoitteeksi.
  Säteitä +~5 k (tasainen kenttä 42 k). (4) Valikko näyttää *Stop AI* koko profiloinnin ajan. Synkka PC:lle ei
  onnistunut (`timeout 60`).

- 2026-11-24 — **0.4.0 liikenteen suunnitelma** (`docs/v0.4-traffic-plan.md`, Codex-kritiikki 5 kriittistä / 8
  vakavaa / 1 pieni, kaikki mukaan §10): muut autot `mapmgr.getObjects()`ista autossa (**ei `active`-suodatusta**:
  `active` = pelaaja istuu, `vehicle/mapmgr.lua:130`), luokitus ja ennuste tien keskilinjaa vasten, pyyhkäisty
  konfliktitarkistin. Jarrutussopimus: oma hätäjarrutuspolku syylle `vehicle`, seuraamisen turvaraja = johtajan
  pysähtymispiste (`leadDecelMax` 10 m/s² yläraja, oma `stopA` + viive), mukavuusväli erikseen, `TRAFFIC_WAIT` ei
  pysäköi eikä päätä ajoa. Ohitus = rajattu manööveri (Codexin yksinkertaisempi rakenne): johtajan kaista suljettu
  staattisena rajoitteena, vastaantulevien kaista varattu lähdöstä paluuseen, näkyvyys säteillä + harja, kaksi
  palautusrataa sitoutuessa, lukittu keskeytys. Kaistatila suunnatuista kaistoista (2+1, käänteinen reuna),
  kaistalle ennen kohtaamista tai hidastus. Tyyliparametrit `fearless/style`en. Järjestys 10.1–10.7, `traffic_on`-
  kieltäytyminen poistuu vasta integraatiotestin jälkeen. Ei uusia tuotekysymyksiä (linjaukset 23.11.).

- 2026-11-24 — **0.4.0 alatehtävä 10.1: liikenteen havainnot** (356cec1, ad790ef, a3b2840; Lua 983/983, Python 23 OK):
  API pelin lähteestä `docs/api-notes.md` §0.4.0 (getObjects kaikista pyörällisistä autoista ilman pelin AI:ta,
  mitat id:llä, `isParked` ei yksin luotettava, kaistamerkkijono vasemmalta oikealle `in→out`, säde osuu maastoon).
  Uudet `fearless/style`, `fearless/lanes`, `fearless/traffic`, `fearless_vtraffic`; vown vain lukee (`st.traffic`).
  Kaistat komennossa **jaksoina** `{n, lf, lb, …}` (litteä per piste olisi +2,4–3,6 kt 24 kt:n rajaan), alun pisteet
  saavat ensimmäiset tunnetut kaistat. Pysäköity = ulkokylki ≤ `PARK_EDGE` 0,6 m tien reunasta (suunnitelman
  `|d| > hw − wid` luokitteli kaistan keskellä seisovan jonon pysäköidyksi). Epävarmuus +0,5 m sivulle jo t = 0
  (§3.3 kirjaimellisesti) — 10.2:n vahti voi tarvita pienemmän pohjan. Rajoitteet: keskipiste `pos`ista, jos
  keskipiste- ja etupääkutsut puuttuvat; sekakaistat (`+-+`) vain lukumäärinä; vakionopeusennuste.

- 2026-11-24 — **0.4.0 alatehtävä 10.2: jarrutussopimus** (2203a67, 8086ea1, efeeca0, ee8e044, 94f35bb; Lua 1005/1005,
  Python 23 OK): uusi puhdas `fearless/guard` (`egoTrack`, `curtain`, `check`, `leadStop`, `comfort`), vownissa
  `VEH`-taulukko (pääpalan 200 localin raja). Hätäjarrutus omalla polulla (thr 0, brk 1 → `slipLimit`), ei run-tason
  stopia; laukeaa, kun viivästetty verho (REACT + obsDelay + 0,1 s) ei enää vältä konfliktia, vastaantulijalle paras
  yritys (`best`). Vahdin epävarmuuspohja `style.guardLat0` 0,2 m, paikallaan seisovan sivuepävarmuus ei kasva.
  Johtajan pysähdys kovana `stopS`:nä (`limEnd "vehicle"`) **vain sen omalla rampilla stopA:lla** (`speed` `opts.stopBrake`,
  ilman optiota bitilleen sama); g* = max(minGap, v·headway, turvaraja väliksi + `followSlack` 0,25 s·v); vakioväli
  30 m @ 25 m/s, 17 m @ 15 m/s (ensin 62/29 m normaalilla jarrutuksella → liian arka "Fearlessille"). Myötäkytkentä
  `aPlan·clamp(1 − vL/v)`, kun sitova raja on `vehicle`. `TRAFFIC_WAIT` profiilin rakennetusta lopusta, jarru pidetään
  (ei hiipimistä). Rajoitteet: ennen 10.3:a centre/full-linja + ennusteen kasvu → väärä hätäjarrutus mutkan
  vastaantulijasta normaalilevyisellä tiellä (testi hw 6 m, autot 3,5 m keskeltä); mukavuusraja koko profiiliin;
  odotuspaikka enintään 5 m ennen pysähdyspistettä; pysäköity polulla = pysähdys + odotus (kierto 10.4).

- 2026-11-24 — **0.4.0 alatehtävä 10.3: kaistatila** (d8b21b6, 1843fda, 3a622db, 1d46beb, c90ebb2, f3d13fd; Lua 1033/1033,
  Python 23 OK): `line.bounds("lane")` (oma puoli jakajasta `LANES.divider` + puolileveys + 0,3 m, reunan puoli kuten
  full; kapea → enintään 0,3 m keskiviivan yli, `p.narrow`; yksisuuntainen / kaistat puuttuvat = full bitilleen;
  `hwGiven` false → CENTRE 1,0 m ajopuolelle; lattia `LANE_MIN_W` 0,3). Kaistanvaihdon kaltevuus 1:15…1:6 **ja
  nopeuden mukaan** `LANE_ALAT` 4 m/s² (briiffin 1:6 @ 25 m/s vaatisi ~11,6 m/s²; nyt ~1:10). Uusi puhdas
  `fearless/lanemode` (laukaisijat lead/oncoming/stopped/crossing `laneSight` sisällä, pito 3 s, kohtaamispiste,
  `slowCap`), `speed.profile` `opts.caps` (ilman bitilleen sama), lf/lb polun näytteille. vown `VEH`:n kautta:
  kaistarajat vain, kun ikkunalla on kaksisuuntaiset kaistamäärät (muuten ennallaan, myös valikon keskilinja);
  kaistalle tulo lyhennetyllä ankkurilla (max(ANCHOR_STILL, v·REACT)); myöhästyminen → hidastus `lane_slow`
  (nopein toteutettava, pidetään kohtaamiseen); kapea kohtaaminen ≤ `narrowMeet`. Mitattu: vastaantulija 300 m,
  25 m/s → kaistalla ~95 m ennen kohtaamista, sivuväli 1,1 m; hw 3,5 + 10 vastaantulijaa → 0 hätäjarrutusta, pienin
  sivuväli 0,98 m (vahtia ei tarvinnut säätää); kapea hw 2,2 → 7,5 m/s, väli 0,61 m. Rajoitteet: kohtaaminen
  keskilinjan `ds`:llä (approksimaatio); kapealla tiellä leveä vastaantulija → vahti jarruttaa (10.4: TRAFFIC_WAIT
  ja varaus); kaistaikkunan rakennus 7 m:n mutkatiellä ~14 ms keskim., huippu 44 ms (Mac, valemaailma) → 10.6:n
  kuormamittaus.

- 2026-11-24 — **0.4.0 alatehtävä 10.4: pysäköidyt + vastaantulevien kaistan varaus** (3c65f18, d34eb1f, 2ec8da9,
  3abd2d3, f98a710, 25678f1, bf6a4e3, 50c9afa; Lua 1066/1066, Python 23 OK): pysäköity auto evaderille
  **synteettisenä solukoettimena** (`fearless/parked`, OBB + `PARK_PAD` 0,2 m, kaikki saman välin pysäköidyt samassa
  poikkileikkauksessa, tien ulkopuoli `unk` → ei piennarkiertoa), id `veh:<id>`, hylkäys ei koskaan lopullinen
  (`obs.retry`, `RETRY_HZ` 2). Evaderiin `ctx.accept` ja `abort(..., retry)`. Uusi puhdas `fearless/reserve`
  (jakajan yli menevä väli `opts.at` = pysäköidyn etupinta, pyyhkäisy aikavälille `[tIn, tOut + reserveTail 2 s]`,
  näkyvyystarve `(s1 − s) + vAssume·tOut + passMargin`, säteet silmäkorkeudelta vastaantulevan kaistan keskelle,
  välimuisti 0,5 s / 5 m, tuntematon = ei näkyvyyttä) — 10.5 käyttää samaa. `leadStop` `skip` sitoutuneille
  pysäköidyille. Rajat: **kaistaraja, jota rajoite leventää** (full vain varalla) — briiffin "full koko varauksen
  ajan" toi linjan vastaantulevien kaistalle jo kaukana ennen pysäköityä (s0 autossa → ei paluupisteen tarkistusta);
  testeissä varaa ei tarvittu. Paluupiste = jakajan ylitys tai aiemmin kohta, jossa pysähdys ei enää mahdu
  (`reserve late`, vahti turvaverkko). Kapea tie, ei mahdu ohi → pysähdys `minGap` ennen kapeikkoa, pidetään niin
  kauan kuin vastaantulija seurataan. Mitattu: sivuväli 0,89–1,27 m, kierron min-nopeus 12–34 m/s (0 vahdin jarrutusta),
  vastaantulija kierron kohdalla → hidastus 2,7 m/s:iin (ei odotusta), paluupisteen keskeytys → odotus 0,6 s,
  `veh_ms` huippu ~2 ms. Rajoitteet: full-tilassa (ei liikennettä näkyvissä) ajolinja oikaisee mutkissa vastaan-
  tulevien kaistan ilman varausta (vain pysäköidyn kierto varataan); estetty tie ja sokea mutka + pysäköity →
  odotus loputtomiin; keskeytys pudottaa koko rajoitelistan (0.3.6); kapeikossa jo oleva / myöhästynyt pysähdys →
  10.3:n narrowMeet.

- 2026-11-24 — **0.4.0 alatehtävä 10.5: ohitus** (4339823, ce48f58, f465dc9, abf6898, 097581a, e3b832b, a9e9447,
  d25c291, 7378ae9, 181f2f3, 2763479, 5b7a003; Lua 1099/1099, Python 23 OK): uusi puhdas `fearless/pass` (`plan`,
  `probe`, `validate`, `backTrack`, `choose`, `endOn`, `drift`, `noneWay`); ohitus = kolmas synteettinen este evaderille
  (`pass:<id>`, johtajan kaista suljettu `[kiinniottopiste, johtajan etupää(T_pass) + passGap]`), varaus ja näkyvyys
  10.4:n `reserve`llä, harja polun `z`stä (`sightStep`), risteykset GE:ltä indeksilistana (solmu ≥ 3 linkkiä).
  Poikkeamat briiffistä (perusteltu): `leadStop` skip `"pass"` ohittaa minkä tahansa luokan; **ei ohitusta ilman
  ikkunan kaistatietoa** (`skip lanes`); ohitusväli vanhenee päätöksen aikana → koettimen loppu + v_L·ikä·1,25 ja
  hyväksynnässä uusi suunnitelma + loppu ehdokkaan oikealla linjalla (`endOn`, `short`-hylkäys pidentää seuraavaa);
  uudelleenrakennus **vain ennen jakajaa** (jakajan jälkeen kiihdyttävä johtaja lukitsee (b):n, jos se on olemassa);
  (b) palaa heti kaistalle, kun tarvittava jarrutus ≤ 2,5 m/s² (`BACK_NOW_A`); vastaantulijan sivuväli
  `style.oncomingGap` 1,0 m; näkyvyys hyväksytään `need − SIGHT_MOVE`; `done` odottaa korin kaistalle (≤ 5 s).
  **"Kumpikaan ei käy" (`none`, kriittinen, Codex 10.7):** vahdin 4 s:n verho piti pysähdystä vastaantulevien kaistalla
  turvallisena → seisova auto osui. Nyt `noneWay`: pysähdys vain, jos se on selvä vahdin epävarmuudella; muuten (a)
  loppuun ja vahdin jarrutus kyseisestä autosta pidätetään (`veh_guard hold`), jos (a) selviää perusepävarmuudella
  0,2 m; muuten vahti jarruttaa. Mitattu: suora 15 vs 25 m/s ohitus ~170–180 m / 6,4 s, sivuväli ohitettavaan
  ~1,85 m, paluu 40–90 m eteen (done odottaa kaistaa), vastaantulijaan ≥ 1,4 m (tavallisissa), `veh_ms` ≤ 2,3.
  Rajoitteet: lähellä seuratessa useita hylättyjä yrityksiä (mäkitestissä ~6 s viive); monikaistaisella tiellä oma
  linja kulkee oman puolikkaan keskellä, ei kaistalla (10.3:n kaistatila) → naapurikaistan ohittaja voisi koskettaa;
  `lanes`-tilassa ei keskeytystä ennen jakajaa; hold-tapauksissa nimellisvara ~0,3 m (pelin ennustevirhe suurempi);
  auto, joka ilmestyy jo nähdylle välille (respawn), voi osua väistämättä.

- 2026-11-24 — **0.4.0 alatehtävä 10.6: risteävät + integraatio** (2a6ee8c, caf142e, 586818a, a0c0377, 52c330e,
  c702f5d, 82b0a74, bfa51a3; Lua 1131/1131, Python 23 OK): uusi puhdas `fearless/cross` (`zones` mukautuvalla
  näytteistyksellä, `decide` ennen/perässä/yield/late, `plan`); vown `VEH.crossStep` (kova `vehicle`-pysähdys,
  lähtöprofiili `VEH.departProf` ilman cross-pysähdystä, `TRAFFIC_WAIT` syy `crossing`, `pass skip cross`, loki
  `cross` vain muutoksista). Poikkeamat (perusteltu): yieldattu auto, joka pysähtyy tielle, pitää vyöhykkeensä
  (`keep`); käynnissä oleva yield pysyy vapautukseen asti; käytävässä horisontissa = ei poistu (∞); `after` ei
  koskaan totta, kun `tAout` = ∞; **vyöhykettä, johon oma auto ehtii vasta horisontin jälkeen, ei päätetä** (väärä
  yield mutkan vastaantulijasta). `vdraw`: seuratut autot laatikkoina luokan värein, risteävän ennuste, cross-pallo,
  ohituksen tila tekstinä. `traffic`-lokiin `mode`. **`traffic_on`-kieltäytyminen poistettu omalta AI:lta**
  integraatiotestin jälkeen; profilointi kieltäytyy yhä. Kuorma: vahdin pyyhkäisy hyppää ajan, jona laatikot eivät
  voi koskea (`sweep opts.vRel` = 1,5·(oma vMax + toisen v) + kasvu + 1 m/s; **kriittinen Codex-kohde 10.7**),
  lähtöprofiili uudelleen vain muuttuneena. Mitattu: integraatio 3 km, 2 risteystä, 10 autoa → maaliin 0 kosketusta,
  0 vahdin jarrutusta, 1 ohitus, yield + go kummassakin fps:ssä (60/68: ~80 s, 24: 128,6 s ohituksen viiveiden
  takia), pienimmät välit vastaantulijaan 1,13 m, pysäköityyn 1,03 m, risteävään 9,7 m; yield hidastaa 28–31 →
  14–15 m/s ilman pysähdystä, pysähtynyt risteävä → odotus 3,7–5,1 s; go-tapaus −0,75 m/s. **`veh_ms` huippu
  2,4–2,7 ms** 20 autolla (ennen 3,4; keskiarvo 0,6) ja 3,6–4,2 ms integraation yield-jarrutuksessa ~47 m/s
  (lähtöprofiilin uudelleenrakennus joka kierros) → **2 ms:n tavoite jäi saavuttamatta, hyväksytty rajoitteeksi**
  (Macin seinäkello, GC-kohinaa; ei heikennetä vahtia). `path_ms` huippu ~21 ms. Rajoitteet: risteävä, joka "go
  after" -päätöksen jälkeen pysähtyy yllättäen kaistalle 50 m:n päähän 30 m/s:ssä → vahti myöhässä, hidas kosketus
  (10.2:n johtajaraja); kääntyvä risteävä heiluu yield/release/late (konservatiivinen); kuormatestissä yksi
  risteävä heiluu yield ↔ release 3 kertaa; myöhäisen ilmestymisen testi (18 m) ei laukaise vahdin jarrutusta;
  24 fps:ssä ohitus viivästyy (busy/horizon/sight-skipit).

- 2026-11-24 — **0.4.0 viimeistely 10.7: Codex-katselmointi koko 0.4:lle** (2091ae2, 1147094 + korjauscommit; briiffi
  `docs/briefs/v0.4-review-fixes-brief.md`). Kuusi toistettua havaintoa, kaikki korjattu regressiotestein:
  (1, kriittinen) `traffic.sweep` ohitti lyhyen kulmakosketuksen näytteiden välissä (`vRel`-hyppy siirsi ruudukon) →
  askeltarkistus paisutetuilla laatikoilla (suhteellinen liike + kierto), puolitus `SWEEP_DT_MIN`:iin, `SWEEP_TOUCH_M`
  0,05 m (polun kulmien näennäinen hyppy antoi muuten väärän hälytyksen); (6) `guard.egoTrack` rajaa hidastuvuuden
  `stopA`:han + viive (profiilin mahdoton pysähdys esti hätäjarrutuksen); (3) `cross`-horisontti ≥ v/stopA + viive + 1 s
  (vahdin 4 s ennallaan, viimeinen keino); (2, kriittinen) ohituksen (b) hylkää lähtökaistan pysäköidyt ja risteävät
  (`START_LANE`, `ahead`) — varsinaista paluupolkua ei rakenneta ennen hyväksyntää (vaatisi evader-koneiston);
  (4) (b):n väli johtajaan ≥ seuraamisen turvaraja **paluusta alkaen** (johtajan kaistalla; tiukka hetkestä 0 toi
  kontakteja), jakajan jälkeen `soft`-varapaluu ilman rajaa (`softB`) mieluummin kuin jäädä vastaantulevien kaistalle;
  (5) `reserve.sightNeed` ei leikkaa kantamaan, tarve lasketaan **sitoutumispisteestä** (ohitus: jakaja; pysäköity:
  paluupiste) ja > kantama → ei hyväksyntää; liikkuvien seuranta `trackRange` 600 m (pysäköidyt `parkRange` 400,
  ohitussuunnitelma `passReach` 400; muuten tavallinen ohitus tarvitsi 420–580 m eikä toteutunut). Integraatiotesti
  paljasti lisäksi: `reserve.check` ei vaatinut vastaantulijalle `oncomingGap`ia (68 fps 0,65 m) → korjattu.
  Codex-uusinta: #1, #3–#6 korjattu; #2:n lähtökaistan suodatin katsoi keskipistettä → korin leveys + oma + `sideGap`
  (a73348f).
  Rajoite jonoon: kaistalle paluu (`line.applyEntry`, lattia 1:15, ankkuri v·REACT) tekee suurella nopeudella
  taitteen → ABS-jarrutus 45 → 16 m/s (integraatiotestin J1-ajoitus sietää nyt kiihtyvyyden).
- 2026-11-25 — **Kaistatilan hidastuskatto ei jarruta vastakaistalla, jos se ei edes riitä** (0.4.2 9e, 8bf2eae):
  pysäköidyn kierron jälkeen vastaantulija laukaisi `lane_slow`-katon (paluu myöhässä), jonka `slowCap` antoi lattiana
  3 m/s, vaikka sekään ei riittänyt (`ok = false`) → vartija jarrutti hitaan profiilin takia, TRAFFIC_WAIT piti auton
  keskiviivan yli 4 s ja vastaantulija osui (25 fps). Katto ohitetaan (`lane_slow skip = "across"`), kun jokin kulma on
  jakajan yli ja katto ei riitä, tai pysäköidyn varaus on ylitetty; riittävä katto toimii kuten ennen myös yli
  jakajan (mutkan sisäkaarteen täysi linja: vcap 18,76). Geometria yksin (keskipiste / koko kori yli) ei erota mutkaa
  kierrosta — linja itse on vastakaistalla molemmissa.

- 2026-11-25 — **0.4.2 Codex-katselmoinnin korjaukset** (970308e, 3c23c39, eb6e10a, 3c33ea6): (1) kaistaleen
  tarkistuksen (`MT.check` ≠ ok) hylkäämää rakennusta ei ajeta, myös luotauksen aikana: tilalle `VEH.meetRoad`
  (sama rakennus ilman kaistaletta → olkanäytteet blokattu → narrowStop) tai pidetty ikkuna; regressiotesti
  injektoi poikkeaman stubilla, koska feikissä linja ei luonnostaan karkaa kaistaleelta (`MT.widen` rajaa) — korjaus on
  puolustus syvyydessä. (2) B1:n `narrowRoom` saa vastaantulijan lähimmän kyljen `VEH.meetEnv`:stä (= `MT.inner`:
  kulmat, korin kiertymä, epävarmuus), sama funktio kuin kohtaamisen sisärajassa. (3) learnin hyppysuoja (`jumpT`)
  vain mitatusta hypystä > 0,3 m (`VEH.jumpCheck`), ei linjatilan nimen vaihdosta. (4) `abortStep` ei kerää
  sivuttaisia abortin merkkejä hyppysuojan aikana (historia tyhjennetään, haku pysyy aseistettuna).

- 2026-11-27 — **0.4.3 5b: pito-oletus tiukkoihin mutkiin** (merge 0904fab): tyylin `gripShare` 0,6 · mu·g
  vahvistamattomille lokeroille, sivusuunnassa täysi ≤ 20 m/s ja lineaarisesti pois 30 m/s:iin (loiva maantie
  ennallaan), jarrutuksessa **vain rampissa mutkaan** (`speed.profile` `opts.curveBrake`, src "curve"; pysähdykset,
  esteet, ikkunan loppu, edellä ajava, vartija, reserve, ohitus ja väistö jarruttavat kuten ennen — jarrupriori
  kaikilla nopeuksilla kaatoi 27 testiä, mm. kosketus pysähtyneeseen autoon), **ei irtopinnoilla** (sora RWD luisti
  18°; näyttö vain asfaltilta), häivytys vahvistuksen c 0,9 → 1. Mutkan raja `kEff = min(|k|, max(0,03,
  mean|k| ±2,5 m))`: jatkuva ja monotoninen, yksittäinen solmupiikki ei aseta rajaa, |k| ≤ 0,03 bit for bit.
  Etumerkillinen keskiarvo hylätty (kumosi rajojen pakottaman aidon S-sivuaskeleen, Codex). ABS-häviö < 0,8 ·
  suunnitelman jarrutus ohitetaan (`abs_low`, ei kuluta jaksoa); linjahäviö ohjausviiveenä (`line_low`) vain kun
  suunnitelma oikeasti käytti prioria. `anchorLine` pitää edellisen linjan auton takana (`carS`) myös takajatkeen
  rajojen yli, auton edessä ei koskaan kovan rajan yli. Luvut: R 30 huippu 12,4 → 15,2 m/s, jarrutus 70 → 40 m,
  90° solmukulma 4,1 → 5,9 m/s, ASPHALT-kierros −11 %. Vastaantulija omalla kaistalla: kierto ilman pysähdystä
  (väli 0,64 m), odotustesti ilman prioria.
- 2026-11-30 — Vastakaistalta seisovan auton paluu (0.4.8 fix D/E/G): takaa tuleva auto on reagoiva kuljettaja (1 s,
  sitten jarrutus aF); aF 3 m/s² ensimmäiset 3 s seisonnasta, sitten 7 m/s² 8 s:iin mennessä, jotta nokikkain-seisonta
  loppuu; ei koskaan sellaisen eteen, joka ei pysähdy 7 m/s²:lla (tiheä nopea virta odottaa = tunnettu raja). Ennuste
  kulkee lähtökaistan johtajan takana, ei vapaana kiihdytyksenä; recheck pitää auton paikallaan keskiviivaan asti.
  Miksi: asiakas: "ei koskaan seiso nokikkain vastakaistalla", satunnainen kolari hyväksytään, ei kuitenkaan leikkausta.
- 2026-11-30 — Hidas liikkuva johtaja mukavuusulottuvuuden sisällä (0.4.8 fix C/F/G): mukavuustavoite ajetaan rampilla
  max(4, 1,2·tarve) m/s², enintään oma jarrukyky, min kaikkien rajojen ja kovan pysähdyksen kanssa (obsHard lopettaa);
  ei tasaista vMax-askelta. Miksi: 23:15:12 täysjarru 2 s, kun 4 m/s² riitti; tarpeen katkaisu (0,7) toi täysjarrun takaisin.
- 2026-12-05 — Päätösloki `dec`/`dec_out` samalla tunnuksella (`did`), piirteet nimi → luku ja puuttuva piirre pois: nolla ja puuttuva erottuvat, piirrejoukko voi kasvaa versiolla (`fv`) rikkomatta vanhaa dataa. Uusi rivi vain toiminnon/syyn vaihtuessa → lokikoko pysyy budjetissa.
- 2026-12-05 — Opittua ohituspäätöstä ei koulutettu 20 käsirivillä yhdestä sessiosta: validointiryhmää ei voi erottaa. Ensin data (4–6 sessiota, ≥ 3 autoa), sitten logistinen regressio varjossa.

- 2026-12-05 — Julkaisu GitHubiin JS-Fi/FearlessDriver, lisenssi GPL-3.0 (parannukset pysyvät avoimina; Lua-modi jaetaan lähdekoodina joka tapauksessa). Julkinen repo saa yhden snapshot-commitin per julkaisu (`git commit-tree main^{tree} -p origin/main`, paikallinen haara `public`), koska paikallinen historia sisältää vanhoja paikallisia polkuja ja muistiinpanoja; paikallinen main pysyy ennallaan. Paikalliset polut ja kotiverkon konenimi pois tiedostoista (asiakas).

## Opit
- Codex-välittäjän kirjoitusoikeus seuraa Claude-session työkansiota käynnistyshetkellä: rinnakkaistyö toisessa worktreessä vaatii, että session cwd on se worktree (5.12.).
- Ajoliikkeen pehmennys pitää mitata pelin ruudunpäivityksillä (45–68 fps): tähtäyspisteen viivästys näytti hyvältä 24 fps:llä mutta jyrkensi liikettä 60 fps:llä (5.12., 51B).
- **GE `main.lua` on Lua 5.1:n 200 paikallismuuttujan rajalla:** uusi ylätason `local` kaataa latauksen ("main function has more than 200 local variables"). Uusi tila ja funktiot moduulin tauluun (esim. `M.wx`) tai omaan moduuliin.
- **`tests/lua/run_tests.lua` on käsin ylläpidetty lista:** test_vown_meet10 puuttui siitä, joten peräkkäinen koko sarja ei ajanut kohtaamis- ja vahtitestejä. `tools/run_lua_tests.sh` globbaa kaikki `test_*.lua`-tiedostot.
- **Luan `pairs` taulussa, jonka kenttä on nil, ei poista avainta perustaulusta:** testiapureiden, jotka ohittavat oletusarvoja, täytyy tyhjentää kentät erikseen.
- **Rinnakkaiset agenttien luajit-ajot hidastavat koko sarjaa yli 60 minuuttiin:** aikaraja (alarm) vähintään 6600 s, kun
  agentteja ajaa samaan aikaan.
- **Kohtaamisen "room 0" voi syntyä myös `line.lua`:n `laneBounds`-funktiossa**, kun kova keskiviivaraja ja oman puolen
  varat sulkevat käytävän.
- **Rinnakkaiset agentit jakavat luajit-prosessit:** älä koskaan `pkill -f` kaavalla (C-paketti tappoi muiden ajoja);
  vain omat PID:t.
- **Paketin koko sarja voi paljastaa regressioita, joita kohdennetut testit eivät** (E: test_vown 250 m este,
  test_grip_drive) → aja koko sarja ennen seuraavaa yhdistystä.
- **Älä muokkaa puuta, jossa koko suite on käynnissä:** testit lataavat moduulit uudelleen testi kerrallaan, joten
  kesken ajon muutettu vown.lua sekoittaa versiot ja tulos ei koske kumpaakaan. Commit ensin, suite sitten (28.11.).
- **Bit-for-bit-vertailu LuaJITin JITillä on hauras (arm64):** kaksi samaa ajoa erosi viimeisessä bitissä 5j-A:n
  mergen jälkeen, vaikka logiikka oli sama (myös getCenterPosition = getPosition erosi). Trace pyöristää toisin
  kuin tulkki, ja milloin silmukka käännetään, riippuu koodin paikasta muistissa. `luajit -joff` → identtinen.
  Bittitestit ajetaan `jit.flush(); jit.off()` … `jit.on()` (test_vown_centre, 0.4.3).
- **Erikseen vihreät haarat voivat kaatua yhdessä:** 5j-A + 5e/5f → "vown lane A" (squeeze-katto jäi voimaan
  pientareen ohituksessa). Merge-kopio kaikista yhdessä ennen viimeistä mergeä, ei vain pareittain.
- Nopeampi ajo siirtää ikkunaketjun vaihetta: piilevä artefakti (ikkunan takajatkeen solmumutka auton takana)
  osui yhtäkkiä profiilin alkunäytteeseen (line jump B 0,38 → 0,78). Kun muutos nostaa nopeuksia, vertaa samaa
  ikkunaindeksiä mainiin, ei samaa hetkeä (0.4.3 5b).
- Ikkunan takaosan geometria auton kohdalla ohjaa: R 25 -ympyrällä vanhan reitin värisevät solmut takaosana
  nostivat 20 fps ohjauksen suunnanvaihdot 0,56 → 0,71/s ja jänne (~11° ympyrästä) vielä enemmän; siksi liitos vain
  saumassa tai jyrkässä solmumutkassa (0.4.3 5a).
- **Jumittava testi pysäyttää koko Lua-sarjan hiljaa:** stdout on lohkopuskuroitu, loki pysähtyy kesken riviä. Aja
  sarja ja yksittäiset tiedostot aina aikarajalla (`perl -e 'alarm 900; exec @ARGV' ...`); jumikohdan saa
  `debug.sethook`-laskurilla, joka tulostaa pinon. (9b: `guard.egoTrack` silmukoi, kun auto seisoi 1e-14 m ennen
  profiilin loppua.)
- **Rajojen "blocked" kaukana edessä ei ole tilanpuute:** luotaamattoman reunan raja on CENTRE, joten kapean tien
  näytteet näyttävät suljetuilta. Pysähdys- tai tilapäätös lasketaan uudelleen, kun reunat luodataan (9b B1, A'1).
- Rinnakkaiset apuagentit samassa scratchpadissa ylikirjoittivat toistensa kopiot (`base`, `mine`): anna jokaiselle oma alikansio briiffissä.
- Katselmoinnin korjaus voi siirtää skenaarion ajoitusta ja paljastaa piilevän puutteen (tässä varauksen sivuväli): aja integraatiotesti kaikilla fps:illä ja vertaa pienimpiä välejä HEADiin, ei vain läpi/hylätty.
- Reittisolmujen (~14 m välein) 0,5 m:n sivuheitto + kevyt Laplace-silotus 2 m:n näytteillä = k ≈ 0,01 → nopeusraja 77 km/h suoralla. Lokien 10 pisteen reittiesikatselu ei näe alle metrin heittoja; simuloi `path.build` + `speed.profile` (scratch-skripti) ennen kuin päättelet syyn lokeista.
- Ikkunakohtainen globaali silotus ilman kiinnitystä siirtää linjaa auton kohdalla ikkunasta toiseen (mitattu 0,5 m / 0,5 s): mittaa liukuvilla ikkunoilla, ei vain yhdellä.
- Nopeusprofiilin eteenpäin-ajo rajoitti vain näytteitä auton kohdan jälkeen. Kun auto oli ikkunan keskellä (GE:n ikkuna alkaa 10 m takaa), `speed.at` interpoloi rajoittamattomasta edellisestä näytteestä: suunnitelma 38 m/s ja jyrkkä hidastus → jarru paikallaan. Valeautotestit aloittivat aina s = 0:sta. Korjattu (auton takana olevat näytteet = v0), regressiotesti `test_speed`issä ja GE:n päästä päähän -testi `test_ge_own`issa.
- Opus-apuagentin konteksti täyttyy ~250k:ssa, kun tehtävässä on sekä iso toteutus että testit. Pilko: toteutus yhdelle, testit seuraavalle.
- Pelin GE-Luan luasocket on hiekkalaatikossa: sallitut kohteet ovat localhost ja yksityiset IPv4-verkot (10/8, 172.16/12, 192.168/16). Macin osoite annetaan numeroina, ei nimenä (api-notes §1f).
- `modScript.lua`:ssa riittää `setExtensionUnloadMode(name, "manual")`; `extensions.load` siellä tuottaa vanhentumisvaroituksen.
- Pelin GPS-reitti: `core_groundMarkers.routePlanner.path` (`pos`, `wp`, `distToTarget`). Earthissa paikallinen reitti kattaa vain ~1 km; koko reitti on `beamngEarth_api.gpsRoute()`.
- Pelissä on kehittäjän MCP-palvelin (Options → Advanced, `http://127.0.0.1:29292/mcp`, `run_lua`). SSH-tunnelilla sen kautta voisi ajaa Luaa pelissä suoraan Macilta.
- **Pelin laajennuslataaja (0.40.6) nimeää exportatun `init`-funktion `onExtensionLoaded`iksi** ("deprecated init()"). Älä koskaan exporttaa modista `init`-nimistä funktiota. Testilataaja (`tests/lua/env.lua`) jäljittelee tätä.
- `gaming-pc.local` ratkeaa Macilla myös IPv6-ULA-osoitteisiin, joihin ei saa yhteyttä ("No route to host"). Siksi synkkaskriptit pakottavat IPv4:n.
- Jos macOS-palomuurin "salli saapuvat yhteydet" -kysely on auki, pelin UDP-viestit eivät pääse aivoille ajoissa (1. ajossa ne tulivat vasta ajon jälkeen). Kysely kannattaa hyväksyä ennen ajoa.
- **Pelaajan syötteet kulkevat pelissä useaa reittiä:** `input.event`, `input.kbdSteer` ja `input.padAccelerateBrake` (kaksi jälkimmäistä kutsuvat moduulin paikallista `event`iä) sekä `input.toggleEvent` (kirjoittaa `state`en suoraan). Ohituksen tunnistuksen täytyy kattaa kaikki, ja `lastInputs["local"]` toimii varapolkuna. Vapautus ei saa kumota pelaajan syötettä: tarkista `input.state[itype].source`.
- **Pelin syötemoduuli pitää yhden arvon per syöte.** Viimeinen kirjoittaja ratkaisee arvon ja suodattimen. PAD- ja KBD-suodattimet pehmentävät useamman ruudun ajan, `DIRECT` ei pehmennä.
- **Näppäimistösuodattimen (0) ohjaus ei keskity paikallaan** (`input.lua`: `lowSpeedCoef`). Paikallaan seisovan auton pyörät voivat olla kääntyneinä, vaikka pelaajan arvo on 0. Älä oleta neutraalia lähtötasoa.
- **Steam Input voi viedä PS4-ohjaimen pelin ohi** (22.11.): Steam teki ohjaimesta virtuaalisen Xbox-ohjaimen ja käytti BeamNG:n aikana työpöytäasetusta. BeamNG näki ohjaimen, mutta mikään ei tapahtunut. Korjaus: Steam → BeamNG.drive → Ominaisuudet → Ohjain → *Disable Steam Input*. Tunnistus PC:llä: kernel-lokissa "Microsoft X-Box 360 pad", `~/.local/share/Steam/logs/controller.txt`:ssä "Queueing activation … app: 413080" (työpöytäasetus).
- **Pelin smart parking brake kirjoittaa `lastInputs.local.parkingbrake = 1` syntyessä ja resetissä** (`input.event`, lähde nil), mutta käsijarrunapin vapautus pysäköitynä kulkee `input.toggleEvent`in kautta, joka päivittää vain `input.state`n. `lastInputs` ja `playerMeta` voivat siis jäädä vanhentuneiksi. Älä käytä niitä käsijarrun tilana (`vehicleController.lua` → `smartParkingBrake`).
- **Pelin AI jäätyy, kun tieverkko rakennetaan uudelleen** (22.11., Earth, korjaa saman päivän aiemman tulkinnan "ajaa esteisiin, koska ei näe niitä"): `mapmgr.setMap` luo uuden `mapData`-olion, pelin AI nollaa reittinsä (`ai.lua:5177`), eikä `manual`-tila suunnittele uutta. AI lakkaa kirjoittamasta, ja syötteet jäävät viimeisiin arvoihinsa. Kaikissa viidessä Earth-ajossa syötteet jäätyivät 3 desimaalin tarkkuudella sekunneiksi heti GPS-reitin hypyn jälkeen. Kolme törmäystä (88–137 km/h) tapahtui jäätyneellä kaasulla, ja jäätynyt jarru 0,425 vei arcade-vaihteiston pakille: auto peruutti 90 s 56 km/h ja kaatui kyljelleen. Tunnistus lokista: `input`-arvot muuttumattomina yli 1,5 s nopeudella > 1 m/s. Korjaus: reitti uudelleen GE:n koukusta `onVehicleMapmgrUpdate` + jumivahti.
- **Pelin AI ei silti näe kiinteitä esteitä:** se väistää vain autoja (`avoidCars`). Earth jättää tielle tolppia ja irrallisia kolmioita, joten esteentunnistus tarvitaan molemmille kuljettajille.
- **0.3.0:n loki oikeassa pelissä:** 49 MB/h (18,9 näytettä/s, 720 B/näyte, Earth).
- **`ai.setMode("stop")` tilasta `disabled` ei käynnistä pelin AI:n silmukkaa** (`ai.lua` setMode: `stop` ja `disabled` ohittavat `updateGFX`in asetuksen). Kukaan ei silloin kirjoita syötteitä, ja edellisen kirjoittajan arvot jäävät voimaan.
- **Pelin AI tallentaa vaihteistotilan vain siirtymässä `disabled` → ajotila** (`saveGearboxMode`). Jos oma AI ajoi arcadella, vieras AI tallentaa arcaden ja palauttaa sen. Arvo `electrics.gearboxMode` päivittyy vasta controller-vaiheessa, joten saman ruudun lukema on vanha.
- 2026-11-28 — **0.4.4 vahdin hitaat radat ja kohinaraja** (merge c85f16f): hitaan radan (alle STOPPED_V) ennuste on
  mitattu siirtymä (M.measured, 0,5–1 s) Hs:n yli ja lisäksi nopeuslukeman hypoteesi H:n yli. STILL_V (0,3 m/s) on
  lukeman suunnan kohinaraja: sen alla lukema viedään tien suuntaan ja kääntyy radan mukana (sivuttaiskohina ei siirrä
  koria ajolinjalle), sen yli kori siirtyy lukeman omaa vektoria pitkin, kulma ennusteesta. Vanhentuneen radan ennuste
  arvioidaan pala kerrallaan takaa tulemisen suhteen, eikä rataa, jonka viimeinen havainto on edessä, pudoteta.
  Peruutuksen tuntemattoman kokoinen auto: 12 m kumpaankin suuntaan ilmoitetusta pisteestä. Codex-kierrokset D–F
  vuorottelivat kohinarajan molemmin puolin (turha täysjarru ↔ myöhäinen jarru); F:n jäännös (lähes paikallaan
  kääntyvä 12 m kuorma-auto + 6 m:n päässä 20 m/s ajava seuraaja) hyväksyttiin tunnetuksi rajaksi.

- 2026-11-28 — **Ohitusrohkeus varjodatasta (asiakas): "lähempänä tuota omaa ajoa"; "Kyllä, rohkeammin"**: AI saa
  ohittaa myös, kun paluuosuus ei näy kokonaan, jos vastaantulijaa ei ole näkynyt eikä liikennekuva ole huono.
  Mittari: asiakkaan varjoajojen (sisäkamera) ohitukset, joissa todellinen marginaali vastaantulijaan ≥ 3 s,
  hyväksytään; < 2 s mahdollisimman harvoin (osa niistä oli myöhemmin ilmestyneitä respawn-autoja, joita mikään
  näkyvyyssääntö ei tunne). Turvaverkko: perutus ennen keskiviivaa, paluu ja vahti, kun vastaantulija ilmestyy.

- Lähteet ja varmuustasot: `docs/api-notes.md`.

- **Esteseurannan klusterin id ei yksilöi estettä sivusuunnassa** (`obstacle.update` yhdistää osumat pelkällä s:llä, ±1,5 m): älä ohita tai luota klusteriin pelkän id:n perusteella, vaan osuman paikan mukaan.
- **Ikkunan s-arvot eivät siirry ikkunasta toiseen** (GE:n ikkuna alkaa auton takaa, uusi joka 0,5 s / 50 m): kaikki, mikä elää yli ruudun (manööveri, jalanjälki), jäädytetään maailmankoordinaatteihin samalla hetkellä.
- Valeauton liukuvaiheen sivuliikkeen pitää tulla samoista akselivoimista kuin kierron: kinemaattinen sivukiihtyvyys "pelasti" vastaohjaustestit keinotekoisella voimalla (Codex 22.11.). Fysiikkatesti `test_vown_countersteer.lua` vartioi tätä.
- **GE:n ikkunan BACK-piste irtoaa reitiltä mutkassa** (~BACK²|κ|/2, 0,5 m @ R 100), ja raakareitin jänteen nuoli on eri ikkunan vaiheessa eri (4 cm @ 5 m solmut R 80): älä koskaan leikkaa ankkuroituja näytteitä raakareitin rajoihin — leikkaus tekee siksakin, jonka seuraava ikkuna kopioi (κ-piikit +50 %).
- **Reunakoettimen uudelleenkoettelu ei ole turhaa:** uuden ikkunan rajat auton lähellä rakennetaan ennen sen oman koettimen ajoa, joten ne nojaavat tiheisiin tietueisiin, jotka uudelleenkoettelu jättää; koettelun ohitus kartan tuomion perusteella rikkoi seurannan (2,44 m R 30:ssä).
- **Bisektoi puhtaalla `git archive HEAD` -kopiolla:** ajuriskriptistä vaihdettu `fearless/edge` ei päädy vownin omaan kopioon, joten "ilman X:ää" -variantit on tehtävä tiedostoissa.

- **Kohinarajan korjauskierre:** kun riippumaton katselmointi löytää enää saman kynnyksen vastakkaisia reunatapauksia
  (turha jarru ↔ myöhäinen jarru), valitse kynnys tuotesääntöjen mukaan, testaa molemmat puolet ja kirjaa jäännös
  tunnetuksi rajaksi; jokainen uusi kierros siirtää vain reunaa (0.4.4 D–F).
- **Kriittisen korjauksen uusintakatselmointi kannattaa:** Codexin uusinta löysi 0.4.8:ssa kahdesti saman Critical-
  löydöksen uudella skenaariolla (vapaa kiihdytys, sitten pidätys liian pehmeä) ja yhden korjauksen tuoman Majorin (0,7-
  katkaisu). Kapea diff + alkuperäinen löydös riitti, ~5 min / ~8 % 5 h -ikkunasta per kierros.
- **Koko Lua-sarja vie ~38 min (L3a:n jälkeen):** aja `alarm` ≥ 3000 s, 1800/2400 katkaisee sen.
- **GE-ikkuna lähtee autolle 0,5 s välein:** kaikki GE-puolen per-ikkuna-työ on jatkuvaa kuormaa (mats: 300 m raja,
  välimuisti, hakubudjetti).
- **Paluun hidastusraja (lane_slow) ei saa lukea juuri ohitettua liikkuvaa autoa seisovaksi esteeksi** — vastaantulevien kaistalla jarrutus vain pidentää oleskelua (q132c).

## Loki

### 2026-12-14 (s49: versio 0.4.39)
**Tehty:** 0.4.39 = q165b + q156n + q156o (c3b79d30: versiorivit, CHANGELOG, README, acceptance-tests). test_link +
ge_smoke 30/0 (koko sarja 2929/0 mergessä 9498bf58, sen jälkeen vain dokumentteja). **Jäi:** PC-synkka ja push
0.4.30–0.4.39 asiakkaan päätöksinä.

### 2026-12-14 (s47: q156o)
**Tehty:** q156o "taakse aiemmin" -tapaus (merge 9498bf58, koko sarja 2929/0). Kaksi juurisyytä: passSlackFits hylkäsi
ennen kohtaamista ehtivän paluutien (poistumisnopeus < 0.7 vL) → tie "a" negatiivisella väljyydellä; ja paluun alettua
swerveStep (q140A) aloitti väistön ulkoreunalle, koska paluulinja alkaa auton kohdalta → seisoi vastakaistalla.
Korjaus: tB <= tMB (ei pysähdystä ennen poistumista) kelpaa; ei uutta väistöä kesken paluun (st.passOutT, 6 s, nollautuu
kun kaistarakennus valmis). Codex: 2×P2 + P3 korjattu. **Jäi:** s0 11 / ttc 2.3 (tB > tMB) kolaroi kuten main.

### 2026-12-14 (s44: versio 0.4.38)
**Tehty:** 0.4.38 = q164c + q164d + q166 + q167 (versiorivit, CHANGELOG, README, acceptance-tests). test_link + ge_smoke 30/0
(koko sarja 2916/0 mergessä 4643cbfe). **Jäi:** PC-synkka (auto mode esti, asiakas ajaa itse tai sallii).

### 2026-12-14 (s43: q164d, polkimien rajasykli loppuun)
**Tehty:** q164:n H (pitoportti 2.5 g*) ja A2 (nil-ramppi) mainiin ilman regressioita (merge 4643cbfe). Pitoportti vain
v ≥ 3 m/s (seisovan/hiipivän auton takana ei pitotavoitetta → TRAFFIC_WAIT kuten ennen). G1b-turvallisuusbugi: auto pysähtyi
vastaantulevien kaistalle → paluu vain takapään perusteella kun kaikki ohitettu ja vastaantulija estää (onc-lippu, myös
noneWayn auto), ja guard ei jarruta jos ohitus ehtii ennen kohtaamista (passAheadFits, marginaali 0). Sokea mutka:
waitedSight vaatii näkyvyysosuuden keskiviivan ylityksessä (ei enää commit-sitten-abort). Skenaariot: crest 772 kaistan
keskelle, "no room" seinät tien sivuille, AGE 602 14 m/s, stoppedCar 85 m (ikkuna 80–90 m, hauras).
Codex: P1 + follow_pump-testi korjattu; P2 sivutieltä liittyjä ja ohitettavan kiihdytys, P3 1.4 m hyväksytty. Lua 2916/0.
**Jäi:** versio 0.4.38 (q164c + q164d + q166 + q167), PC-synkka.

### 2026-12-13 (s36–s37: rinnakkaiset Sonnet-agentit worktreissä, q132c, versio 0.4.36)
**Tehty:** s36 asiakkaan pyynnöstä rinnakkaiset Sonnet-agentit worktreissä, yhdistetty mainiin: q137b (kolme kolarinuppia
— evade margin, squeeze gap, lead confirm — oppivat varjossa knob_sample-tapahtumista, ei vielä käytössä), q137c (opetuksen
kohtaamiskustannus jatkuva near-vakavuus q155-surrogaateista, dataset builder 17), q103 rauhallinen puoli < 100 % ja vaihe B
ohitukset < 100 % (enemmän näkyvyyttä, 30–40 % ei ohita liikkuvaa), q132b (paluu heti ohitettavan taakse kun way back myöhässä).
s37 q132c juurisyy (Codexin löytämä): paluun aikana laneCapsStepin lane_slow piti liikkuvaa leadia seisovana (vO=0) → auto
jarrutti alle leadin nopeuden vastaantulevien kaistalla. Korjaus: VEH.retLead/retOncNear, back=true sille autolle + paluun
laukaisu ennustaa saavutetulla hidastuvuudella. q132-testi palautettu (oli parkattu).
Codex s36: 0 kriittistä, kaikki vakavat korjattu; hyväksytyt rajat briiffeissä. Versio 0.4.36 (CHANGELOG).
**Jäi:** PC synkattu 38345cd4:n tasolla (asiakkaan lupa "Synkkaa sitten").

### 2026-12-13 yö (ohjattu ajo "jarrut" s17–19: sillat pois opetuksesta, 0.4.29 PC:lle, ajoanalyysi)
**Tehty:** recover.py stall_windows (sillat, 911fd33). 0.4.29 synkattu PC:lle. Ajo 012516 (0.4.29, 150 %, hiekka):
hiekka nopeampi kuin 0.4.25 (median +12 %, p90 +23 %), ABS-jarrupito nousee 0,29→1,0; sivupito ei nouse.
**Jäi:** (A) myöhäinen jarrutus tien keskellä seisovaan autoon (kolari 236 s), (B) eskalaatio ei lauennut 57 s jumissa.

### 2026-12-13 (ohjattu ajo "jarrut" s15–16: julkaisu 0.4.28/0.4.29, q137 lokipohja)
**Tehty:** 0.4.28 + 0.4.29 pushattu ja julkaistu (v0.4.28-dev b9d5b50, v0.4.29-dev 7ccf12c, omat snapshotit ja zipit).
q137: kolarinuppien inventaario docs/briefs/q137_crash_knobs.md + `crash_knobs`-lokitapahtuma ajon alussa + Python RawLog.knobs.
**Jäi:** oppimisvaiheen laajuus asiakkaalle; PC-synkka.

### 2026-12-12 myöhäisilta (ohjattu ajo "jarrut" s14: q134b, versio 0.4.29)
**Tehty:** q134b seisontaeskalaatio tasot 1–2 (Sonnet, merge 8be90e0). Codex 3 kierrosta: esc_reset commitissa, flipOk
(mitattu toinen puoli), flip ei ylitä keskiviivaa missään päätöksessä (VEH.flipCrosses accept-kääreessä), abs-nopeus,
vCap kavennetulle. Versio 0.4.29, koko Lua 2768/0.
**Jäi:** taso 3 (ryömintä ≤ 0,5 m esteen yli) → q134c: tutka ei mittaa korkeutta.
**Opit:** älä muokkaa tiedostoja kun koko sarja ajaa samassa työpuussa (pysäytä ensin); flip-tyyppinen muutos vaatii
tarkistuksen yhteiseen accept-kääreeseen, ei vain yhteen polkuun.

### 2026-12-12 ilta (ohjattu ajo "jarrut" s12–13: q134, versio 0.4.28)
**Tehty:** q134 Sonnet-diagnoosi (docs/briefs/q134_standing_car.md): poikittain seisova auto ei ollut kenenkään (parked.lua
blocks() "same" vain 35° kartiossa) → korjattu (merge 32ba192). Codex: Serious 1 risteyksen väistettävä → VEH.crossYields
(f5d3eea); re-review Serious 2 pysäköity jäi ikuisesti → crossYields ohittaa class "parked"; closed. Versio 0.4.28 e0e65b2, koko Lua 2748/0.
**Jäi:** q134 A (hiekkatie, parkki + este rinnakkain, käytävä liian kapea) ja B (jono molemmilla kaistoilla, piennar 0,33 m
liian kapea) eivät gate-bugeja → seisontaeskalaatio-ehdotus asiakkaalle. Teleportin jälkeinen lane_entry ennallaan.
**Opit:** run_lua_tests.sh -j N > moduulimäärä → tyhjä worker antaa exit 1 vaikka 0 failia.

### 2026-12-12 (ohjattu ajo "jarrut": q133a, q103 vaiheet 1–2, q136, versio 0.4.25)
**Tehty:** q133a lead flicker (fe4a52c, LEAD_CONFIRM_S); q133b ei koodia (analyysi §6), q133c kirjattu (§7); q103 vaihe 1 taso
30–150 % (099575e + 4282028); q103 vaihe 2 mutkan yli-pito (f684859 + korjaukset 80605f4/f7d720c/1832fde/c180413/2e37d9e);
q136 nurmi/sora/dirt-piennar near-ohitukselle (dabd243 + 4c9a253 + 8ee08f8/01a63f0); versio 0.4.25 (24bbd4c). Codex 2 kierrosta:
1 kriittinen + 8 vakavaa korjattu, toisen kierroksen jäännökset korjattu (pienet hyväksytty: 15 m mutkaraja, fitCall
pudottaa smats+mats kun mats ei mahdu, ensimmäisen skaalaamattoman framen t0 = t1). **Jäi:** PC-synkka (kysytään),
opeta + hiekka-analyysi kun PC päällä, q132b/q133/q134/q135/q137, q103 vaihe 3 (alle 100 %).

#### 11.12. illan 0.4.23-ajon havainnot (siirretty HANDOFFista)
- q132 (bad 223.0, asiakas: "ei palannut väliin johon olisi voinut mennä vaan jarrutti niin että samaan suuntaan ajava
  ohitti sen"): ohitus 24667:n (data-arvonta side flip, void → far) alkoi heti edellisen paluun perään 213.74 (cars 1,
  aukko dFront 14.6 m, vastaantulija 24567 tiedossa). veh_guard jarrutti OHITETTAVAN takia 214.67 ja 215.32
  (51.7 → 44 m/s), 215.90 exit lock b (carA 24567), 216.45 unlock whyB "brake" → choice none, gapWhy "behind"
  (passGapNow vaatii olevan jo ohitettavan edellä) → guard jarrutti vastaantulijan kaistalla 4.5 m/s:iin, paluu
  221.59 ttc 2.11, opp leave onc_t 0.89. Koodi: vown.lua ~16040–16110 (choice none / passGapNow / hard backTrack).
- bad 199.3: 29 s 24674:n takana (champ k 0.6): model hold, sight, cross, rebuild "short" ~20 m ×4, near_* skipit.
- Lokin muut huomiot (ajo jatkui GE 542 asti): KOLARI 467–470: 76–89 m/s, jarrujen "heat" stop_cap 8 → 4.4 m/s²
  toistuvasti (nine ilman ABS:ia), hidas 24667 (11.5 m/s) ilmestyi 192 m:n päähän → väistö vastaantulijan kaistalle,
  törmäys 24567:een (onc_t 0.36). Jono: q133 jarrujen kuumeneminen nopeussuunnittelussa. Ajon jälkeen 24567 seisoi
  tiellä: 58 s odotus, pass skip "standing" ×10, veh_guard wait → jono q134 (seisovan / kolaroituneen auton ohitus).
  Ei yhtään near-puolen ohitusta (near_narrow / near_late / near_speed). 12 enc-tapahtumaa (3 draw).
- q132 TEHTY osittain (d0e3210, 0.4.24, koko Lua 2664/0): vahti ei jarruta ohitettavan takia ulosmenossa. Nopea paluu
  ohitettavan taakse = q132b (Codexin preferNow rikkoi X-C1:n; katselmointi: tarvitaan aika-väliin vs ttc -malli;
  pysäköity testi docs/briefs/q132_gap_return.md:n lopussa). 0.4.24 synkattu PC:lle.
- q135 (asiakkaan kuva 23:19, data/pc/screenshots/20261211_2319_wide_road.png, US 12, 2+2 kaistaa, hw 7.6): line.HW_MAX
  = 6 rajaa puolileveyden → auton käyttöalue ±5.6 m reitin keskeltä; lisäksi GPS-reitin keskiviiva ~1.2 m oikealla.
  Ehdotus: HW_MAX kaistamäärän mukaan kun kaistat tiedossa (4 × 3.6 / 2 + vähän), keskiviivan siirtymä erikseen.
- Jonossa: q132b, q133 (jarrujen kuumeneminen nopeussuunnittelussa), q134 (seisovan / kolaroituneen auton ohitus), q135.



### 2026-12-11 ilta (ohjattu ajo "malli": q131 mallin vaihe 1, versio 0.4.23)
**Tehty:** suunnitelma + Codex-kritiikki (docs/briefs/q131_model_phase1.md); paketti A (learn_after_drive.sh, deploy_learned.sh, champion/challenger-portti, vikaikkunat, enc-rivit); B (tiedostomuoto 2, arm per kohtaaminen, dec/dec_out/enc-lokit, kova minimi skaalaamatta, 0.4.23); C1 (datatilan avaus 1: puolen vaihto + k 0.8/0.6, EXPLORE_P 0.25); D (mfv 3 -malli valitsee puolen ja k:n). Codex-katselmoinnit A, B+C, D korjattu. Koko Lua 2663/0, Python 301. CHANGELOG/README/acceptance-tests 0.4.23.
**Synkka:** 0.4.23 synkattu PC:lle asiakkaan luvalla ("Synkkaa", 11.12. ilta; tools/sync_mod.sh, passnet_weights.lua PC:llä koskematta, ei eroja jäljellä). launchd-ajastukseen ei vastausta → ei asennettu. Validaattori: 8/8 PASS, Python 301.
**Jäi:** ensimmäinen oikea learn_after_drive.sh-ajo asiakkaan 0.4.23-ajon jälkeen; C2 (tail/gapS/runT) ja katselmointien "ei nyt" -kohdat myöhemmin.

### 2026-12-11 (HANDOFF-arkisto: vanhat jatkokohdat 1–4 ja jono siirretty tänne HANDOFFin tiivistyksessä)
1. SYNKATTU 7.12. klo 16:40 asiakkaan luvalla (9858991): q109 C (flex), q112 (kaistat), q110 (tiellä pysyminen), q111 (ABS:tön jarrutus) ja
   katselmoinnin korjaukset. Pelissä kokeilematta. Seuraava synkka vain uudella luvalla (sync21.sh scratchpadissa, tools/sync_mod.sh varalla).
2. Pelissä katsottavaa: `path`-rivien route_fix / fix_w (> 0 asfaltilla) / route_ms, route_hold; lanes_n moottoritiellä; pass mode "lanes";
   stop_cap noabs_up; turn crawl (2/2 done 7.12.); flex dec-riveillä.
3. TILA 8.12.: MAINISSA, PC:llä EI (koko sarja 2600/0, Codex katselmoi 2 kierrosta): q122:n Codex-korjaukset, q125 D peruutus, q126 turhat jarrutukset,
   q124 piennarohitus, q128 liittymien kapeat reunat (WIN.bridgeNarrow). CHANGELOG 0.4.21 päivitetty.
   SYNKATTU PC:lle 11.12. (b635438, ei eroja jäljellä); seuraava synkka vain uudella luvalla, ohje varalle: kun asiakas sanoo "Synkkaa" ja peli on kiinni: scratchpad/sync21.sh (vie mainin HEADin), tarkista erot, Ctrl+L ja Ctrl+R.
   (e) Pelissä katsottava: pass-rivit side "near" (start uOut / vNeed / gapStart, done sideGap, skip near_*, near_brake), veh_guard-jarrut niiden aikana, ruutuaika (pitkä
       luotaus vain > 26 m/s, edge REACH_FAR_T 10 s); bad-merkit; lim=vehicle-jarrutukset kaukaa; phase "stretch" gap-ohituksissa; liittymät moottoritiellä.
       Tunnettu: ohitettava, joka ajautuu >= 1 m/s vasta ~35 m ennen rinnalle tuloa, osuu (hyväksytty). vownissa st.rhd == true = VASEMMANPUOLEINEN liikenne.
   (g) q129 TEHTY 11.12. (0.4.22, mainissa JA PC:llä, pelissä kokeilematta): evader-luotauksen (avain "evade*") budjetti yli 30 m/s 120 + 11/(m/s), max 720;
       ohitettava auto saa suojassa kapean verhon (meetLat0 0.1 + 0.03 t) vasta kun oma kori on jo sivulla, sama gen, varma nopeus
       (VEH.guardPassing). Sim: 80 m/s auto 200 m edessä -> ohitus alkaa 163 m päästä (ennen 32 m). Bad 11.12. 16:52 loki ge_t 705.7 = sama
       vika (22 ohituspäätöstä yli 30 m/s, 1 lähti). Codexin jäljelle jääneet: COMMIT_LAT 0.3 m "moved" voi yhä osua kovassa vauhdissa.
   (h) q130 UUSI (bad 11.12. 16:18 loki ge_t 205.2): rakoon paluu 47 m/s -> pass_back dur 0.06 s, lim=curve 11.6 m/s, täysjarru 46 -> ?;
       liian jyrkkä paluulinja (vrt. q128:n "liian jyrkkä kaistanvaihtolinja"). Selvitä ensin.
   (f) SEURAAVAKSI: puolen valinta vasen → oikea → keskeltä (asiakkaan ajo, docs/briefs/q127_owner_flat_out.md: mediaani 245 km/h, AI 100). q128:n loput (q126-briiffin loppu):
       ge_t 257.9 auto ajaa ladatun kartan reunalle 56 m/s (tarvitaan win_dump joka ikkunasta map_updaten ympärillä), kaistanvalinta 3 kertaa 2,2 s:ssa, jyrkkä kaistanvaihtolinja.
   (g) AUKI: q125 C kapea hiekkatie (briiffin loppu); q122a kohta 3 (valmis suunnitelma ei lähde kaukaa); väli 0,88 s eikä 0,5 (q118); lokin 201806 seisonnat ge_t 3600, 4200, 4500,
       4740, 5220, 5340; moottoritieloki ge_t 5442- (190 km/h, jarrutti 200-350 m ennen hitaita, nyt runHold).
   TIIVISTYS 20.16 asiakkaan pyynnöstä: kesken jäivät taustalla koko sarja (bxj2qdosv → scratchpad/full117.log), Codex-katselmointi (agentti a596f756425a03693) ja
   q123 (Sonnet a69e4d70582ac8cb1, muokkaa brain/ mainissa, commitoi itse). Lue tulokset → korjaa Codexin oikeat löydökset (pienet itse, isot Sonnetille) →
   CHANGELOG 0.4.21 → kysy synkkalupa. Sitten q122 Sonnetille (osiin: ensin diagnoosi lokista, sitten pieni muutos).
   ASIAKAS 20.00: mallin kanssa voidaan odottaa, että se osaa päättää ja oppia automaattisesti muitakin oleellisia asioita kuin milloin ohitetaan → EI
   vientiä nyt; rakenna opittavat arvot (q122 rohkeus, vastaantulijamarginaali, q118 väli, q124 puoli, kaistanvalinta) ja lopuksi automaattinen opetus ajon jälkeen.
   JÄRJESTYS sitten: q122 ohitus vauhdilla (TÄRKEIN; rohkeus ja vastaantulijamarginaali opittavina arvoina) → q124 piennarohitus (asiakas: mukaan) → q120
   väistö ensin, jarru vasta tarvittaessa → q118 väli opittavaksi → q121.
   APUAGENTIT VAIN SONNET (asiakas 7.12.); Opusta pyydetään asiakkaalta erikseen. Pääsessio Opus High.
   Dataa klo 19.49: fv 2 -aloituksia 204 (done 51), omia ohituksia 920 / 652 puhdasta. Pois opetuksesta: recover.py LEFT_OUT (3 ikkunaa).
4. Malli: EI vaihdettu; opeta uudelleen q106:n jälkeisillä ajoilla: tools/fetch_logs.sh → `python3 -m brain.dataset data/pc/logs --all` →
   `python3 -m brain.learn data/learn/rows.jsonl --hand-all --export mod/fearless_driver/lua/common/fearless/passnet_weights.lua --drive`.
   Vertaa aloitusmalliin ja `pm`-ryhmiin (7.12.: go 52/98, spent 7/18, try 5/11, rule 4/9). Asiakkaan ajatus 7.12.: malli voisi oppia
   ohituksen jouston (PASS_LONG) itse. Sitten q103 (taso 30–150 %, docs/briefs/q103_level.md).
Takaisin sääntöihin: poista passnet_weights.lua (tai vie ilman `--drive`) ja synkkaa. Testit eivät lataa painoja (env.lua).
Yksi testi kerrallaan: `LUA_TEST_ONLY="osa nimestä|toinen" tools/run_lua_tests.sh test_vown_pass`.


## Jono (avoimet; yksityiskohdat PROGRESS.md → Loki)
111 [x] (oppii mitatuista jarrutuksista, profiilin brake.noabs, vaatii yhden täyden jarrutuksen) aBrk väärin autoilla ilman ABS:ää: bx rally 2,9 m/s² (NOABS_STOP_SHARE 0.35, kiinteä), lokissa oikeasti 8–9. Korjaus: mitattu jarrutus saa nostaa
   arvoa (profiiliin), Junker-tyyppinen heikko auto pysyy varovaisena. Tee ENNEN mfv 2 -opetusta; muut arvot (aAcc, aLat, vivacen aBrk) järkeviä.
   Data 7.12. klo 14.40: fv 2 -aloituksia 13/150; PASS_LONG-ajot (123006 alkaen) 31/51 valmista, aiemmin samana päivänä 101/187. Crawl 2/2 done.
124 [x] (mainissa 8.12., pelissä kokeilematta) asiakas 7.12.: piennarohitus oikealta mukaan (ajo ja malli): docs/briefs/q124_shoulder_pass.md, q122:n jälkeen.
122 [ ] TÄRKEIN q117:n jälkeen: ohitus vauhdilla (asiakas ohitti samalla Covetilla ~32 autoa 4,7 minuutissa, AI 3/29 21 minuutissa): docs/briefs/q122_run_up.md.
121 [ ] 183105 (Covet turbo, hiekkatie hw 2.8, 7.12. klo 19): keskeytetyn ohituksen paluu omalle kaistalle osuu ohitettavaan: ge_t 2841, 2937, 3352, 3522 (4/6 kolarista);
   2484 vastaantulija keskellä tietä. Asfaltilla 65 min alkaen 29 aloitusta, 3 valmista: back 11, no_exit 5, validate 6, rebuild 3 → no_exit tutkittava q117:n jälkeen.
120 [ ] asiakas 7.12.: äkkiä kääntyvää autoa pitäisi väistää sivulle (piennar), ei vain jarruttaa: docs/briefs/q120_dodge_moving.md, q115:n ja q117:n jälkeen.
119 [x] asiakas 7.12.: pelin autojen äkilliset U-käännökset: niihin törmäämisestä ei rangaista mallia (dataset-sarake turner, Sonnet-agentti mainissa, vain brain/).
118 [ ] asiakkaan idea 7.12.: seuraamisväli opittavaksi (vauhtiin sopiva, "bemarikuskimainen"): docs/briefs/q118_learned_gap.md, q117:n jälkeen.
114 [x] (vain pääristeys estää ohituksen; loki jleg, jown) risteykset luetaan samoin vain yhdeltä puolelta (isJunction, junctionLegs): valmis korjaus docs/briefs/q112_junction_legs.patch.txt, EI käytössä:
   pass.lua:783 kieltää ohituksen risteyksen yli, joten korjaus vähentäisi ohituksia paljon. Ensin sääntö rohkeammaksi (lanes-tila ja pienet sivutiet vapaiksi).
112 [x] (kaistat molemmilta puolilta, yksisuuntaisuus ei leviä kaksisuuntaiselle) ISO LÖYTÖ: kaistat ja yksisuuntaisuus luetaan kartasta vain yhdeltä puolelta → moottoritie oikeaan suuntaan = "kaksisuuntainen 8 m" (143727: 72 %
   ikkunoista ilman kaistoja). docs/briefs/q112_lanes_width.md. TEE ENSIN. 113: mitattu leveys, ei koskaan vastaantulijoiden ajoradalle (kaide).
   110 laajeni: lähireitti hyppää viereiselle tielle → 4 off_road-pysähdystä I-90:llä; asiakas: matkaa jatkamalla reitti palaa (osa D).
110 [x] (kytketty main.lua M.fix.route + M.hold; loki route_fix, fix_w, route_hold; Codex-katselmointi ja koko sarja kesken) ASIAKKAAN PÄÄTÖS 7.12.: jos ollaan tiellä, pysytään tiellä. 143727: paikallinen reitti oli 534 m suora maaston yli → 2 kolaria, vaikka
   Earthin koko reitti (gpsRoute) kulki oikeaa tietä. Suunnitelma docs/briefs/q110_stay_on_road.md (Earthin reitti + keskitys asfalttiin).
   Alkaa, kun q109 C:n koko sarja on ajettu (ei Lua-muokkauksia sitä ennen); Opus-agentti (Codex KELTAINEN klo 17 asti).
106 [x] 4a4778d (PC:llä 7.12.) 27/38 vapaan tien luovutuksesta: ohitettava kiihdytti (esim. 15,9 → 21,8 m/s) yli lukitun päätepisteen; AI kiihdytti täysillä.
   PASS_LONG 35 m lisää, kun vastaantulijoita ei seurata; passEarly palaa heti kun ollaan ohi (suora 6,2 s, ennen 6,9 s).
109 [ ] ASIAKKAAN PÄÄTÖS 7.12.: neuroverkko laajenee: ohituksen jousto → kohtaamiset → tiukat käännökset → esteiden väistöt → ajolinjat. Syötteiksi
   auton kyvyt × tien pinta (pito, kiihtyvyys, jarrutus). Verkko saa parantaa säätöarvoja, ehdottomat rajat koodissa. Kirjoita
   suunnitelma (docs/nn-research.md, learning-plan §10.6) q103:n yhteydessä; Codex-kritiikki ennen koodia.
108 [ ] pysähtynyt vastaantulokaistalle (standA2-testi, x −1,87): paluu omalle kaistalle kesti 12 s (ennen 5 s), ei kontaktia.
98 [ ] pelin bugi yöttömässä yössä (7.12. klo 9.20, lat ≥ ~65,73, pelin pvm 20.6.): getSolarNightWindow → nil → traffic/vehicle.lua:604
   kaatuu joka ruudulla ja katkaisee onUpdate-ketjun → meidän GE-osa seisoo (ge_t jäätyy, watchdog-stop, ei tiedataa). Kierto:
   modissa suojattu getSolarNightWindow (nil → yö/päivä-arvot auringon mukaan). Odottaa asiakkaan lupaa. data/pc/gamelog/20261207.
99 [x] kolarin jälkeen pelin postCrashBrake painoi käsijarrun → tulkittiin ohjauksenotoksi → datatila jätti romun seisomaan
   (7.12. 7,5 min). vinput isCrashBrake → vdrive "drop". Näppäimistön käsijarru ei ota ohjausta, kun crash brake pitää.
   Testit 219/0 (vdrive, vown, datamode). PC:llä 7.12.
100 [ ] ulosajo 7.12. ge_t 1077.2 (095106, vivace, 29 m/s): uusi ikkuna siirsi linjaa 1,5 m → lat 9,6 m/s², lost_control, kaide.
   Bad-merkit: 1641 guard pumppaa täysjarrua ohituksen lopussa (25454 → 25474), 1671 turha hidastus 31 → 4 m/s, vastaantulija mahtui.
101 [ ] asiakkaan toive 7.12.: AI ajaa myös ilman reittiä, seuraa tietä. SAMA TYÖ: kun Earthin reitti menee maaston läpi, seuraa tietä
   kunnes reitti palaa tielle (ei aja maastoon eikä pysähdy). (Ei korjaa 98:aa: koko GE-osa seisoo.)
104 [x] 7.12. klo 10.57 ajuri kaatui väistössä (evader.lua probe nil, vain lokirivi) 26 m/s → romu; datatila yritti käynnistää romun
   ("off_route") ja luovutti. Korjattu: cur.probe; romu korjataan ennen uudelleenkäynnistystä; auton hylkäämät startit → yksi
   palautus ennen luovutusta. Testit 507/0. PC:llä 7.12.
102 [ ] asiakkaan idea 7.12.: testaa ajo eri FPS-arvoilla (30 / 60 / rajoittamaton), koska monen kone yltää vain 30 fps:ään. Pelin
   taustarajoitin (fpsLimitBackground) käy testiin; sama auto ja reitti. 7.12. 101707 (etk800) ajoi klo 10.19 alkaen 30 fps:llä,
   sitten raja 60 → vertaa cost-rivien fps:ään, ja huomioi 30 fps -osuus ennen mallin opetusta.
103 [ ] yksi taso-% limit capin ja aggressionin tilalle (asiakas hyväksyi 7.12.): 30–150 %, 10 %:n portaat, oletus 100. Suunnitelma
   docs/briefs/q103_level.md (valmis, Codex-kritiikki huomioitu; vaiheet A–C). Asiakkaan päätös: alin taso (30 %) ajaa MUUN LIIKENTEEN MUKAAN eikä
   koskaan ohita; ei siis matalaa kiinteää huippunopeutta. Koodaus vasta 0.4.21-ajoista opetetun mallin jälkeen.
93 [x] b85c326 ohitus viedään loppuun vapaalla tiellä: PASS_SPARE 10 m (ei vastaantulijaa, ei paluuta jonon väliin, lead ≥ 8 m/s),
   PASS_END_GAP 1 m, PASS_EXIT_HOLD 0.5 s. Testissä lead 15 → 18 m/s ohitetaan (20 m/s ei vielä: vaatisi linjan jatkamista
   kesken ohituksen). Uusien sääntöjen 44 paluusta 17 + 7 kuuluu tähän; 88/132 oli vanhoja lokeja. Codex katselmoi:
   3 korjattu, hyväksytty riski: spare voi siirtää paluun risteysalueelle (kuten vanha agePad); mutkassa ~1 m mittavirhe.
   Auki: `oncoming`-abort 0,1 s aloituksesta (225017, 5 kpl F4:llä).
94 [ ] vauhdilla ohitukseen: asiakkaan dv lähtiessä mediaani +20,6 m/s, AI +1,5 (AI hidastaa ensin perään)
95 [ ] downforce-autot (fr04, CarbonWorks F4): grip.lua K_MAX 1.3, eikä rajahakua yli 50 m/s → alinopeus nopeissa mutkissa
92 [x] a5415a4 hetken epäselvä auto (oncFree) ei enää peru rohkeaa ohitusta: passFreeGrace 0.65 s, vain omalla puolella;
   `sight`-abort kirjaa nyt boldWhy:n. 12 vanhaa sight-aborttia, useimmissa näkymä riitti.
79 [ ] ohitus jää vastaantulokaistalle: lock none whyB brake v 33 + evade keep `unprojected` → guard täysjarru (merkki 8)
80 [ ] turn_room `step`; risteyksen yield-täysjarru → peräänajo (merkki 5); run start nopeudessa ohjauksenoton jälkeen →
   turn park (merkki 9). (`legs` → q88, kuva data/pc/screenshots/20261206_1643_turn_room_legs.png)
81 [?] peli jäätyi 13:00 (Earth odotti lohkoa 46 s); seuraavalla kerralla CPU-tila ennen sulkemista.
83 [ ] piennarohitus nearside (asiakas: "aina kun mahtuu"): evader src pass, shoulderGround(dir nearside), Δv ≤ 15,
   v ≤ 25 päällystämättömällä, ei jakoviivan ylitystä, abort jos lead siirtyy reunaan
85 [ ] q78 jäljelle: (i) guard jarruttaa seisomaan ~5,6 s vastaantulijan leikatessa sisään (ii) liikkuvan
   vastaantulijan envelope pitää stopin vaikka room-0 purettu (iii) seisova vastaantulija class "stopped" → narrowStop
   ei koske. Hug jää ~0.26 m reunasta. (iv) q86: mahtuvan jonossa olevan B:n ei-pysäytys-haaralle oma testi.
87 [x] 7f553c3 recovery eteenpäin 200–400 m reittiä pitkin samaan kohteeseen + tuore reitti ennen kohteen arviointia
   + 2 s backoff (PC:llä 6.12. ~17:00). Codex-katselmointi → korjaus omalle kaistalle, maa ≤ 1.5 m (7e2d708).
   Hyväksytyt riskit: GPS-kohteen vaihto kesken datatila-ajon; 3 s jälkeen vanha reitti kelpaa; 50 m askel node-väleillä.
88 [x] 28151cd risteyskäännös saa käyttää poistuvan suoran, jota naapuri-ehdokas varasi muttei tehnyt kaarta (16:43
   legs). Codexin "rajaa junctioniin" hylätty (16:43 junction=false). 16:35 aikaisempi sisäkaarre jäljellä:
   vakaa lähestymisgeometria ikkunoiden välillä + luotaus ajoissa, takaakselille ≥ 5 m sisälinjalle ennen kaarta.
89 [~] FPS: q90 commitoitu (risteysodotuksen lähtöprofiili vain epäselvissä tapauksissa; koko Lua 2386/0). Paikallinen
   säästö ~1.8 ms/ruutu; beamtal-piikkien (21–35 fps 17:16–17:18, turn 10–13 ms) koko hyöty mitattava pelissä (cost-rivit).
   Auki: käynnistyksen 316–352 ms hitch, lane_pass/window_build/drive_rebuild 8–9 ms piikeissä.
91 [ ] ratin väpätys (~3 Hz, rear slip betaR jitter) — kolme yritystä rikkoi integraatiotestejä, ks.
   docs/briefs/q91_steer_flutter.md (seuraava: suodatus vain tasaisessa linjan seurannassa).
87b [ ] asiakkaan toive: katkon kierto maastoa pitkin ja paluu tielle. Lokissa ei sivumaaston korkeuksia → ensin luotaus.
   16:38 katko = 0.5 m seinä/porras 2.2 m leveä + 4–5 jumissa olevaa liikenneautoa.
84 [ ] Q3 "close up when only div holds" (ohitus: aja lähemmäs, kun vain divider-etäisyys estää)
70 [ ] mutkakosketukset muurissa (Italia) · 71 [ ] väärät `obstacle`-pysäköinnit (evade `long`)
74a [ ] guard.lua ~897 lead-seinän sisällä tavoite leadin nopeus · 74d [ ] evade-plan samassa esteklusterissa
75b [ ] vanha ikkuna, kun uusi 'line' hw_n 0 · 75c [ ] pass.lua M.edge(v) kytkentä · 73b-iii [?] pass prep nuoresta
62 [~] FPS-piikit · 57A · 59 · 56 · 54/38 · 47 · 49 neuroverkkopolku · 43 · 35 · 34/27/33/32/29/30/31


### 2026-12-07 yö (q92–q97: ohitusmalli, versio 0.4.21)
**Tehty:** keskeytyvät ohitukset (a5415a4, b85c326); arvomalli lopputuloksista (ce15e94, nn-research §11); malli päättää ohituksista, opittu ja oppiva tila (q97); aloitusmalli 64e330e5d0d0 lokeista 0.4.13+ (406 AI-aloitusta + asiakkaan ohitukset). Codex katselmoi q93, q96, q97.
**Opittu:** `dec_out.dmg` on usein 0 kolarissakin → vauriot telemetriasta; datatilan korjaus pudotti kolariohituksen datasta. **Jäi:** PC-synkka, pelitesti, opetus 0.4.21:n ajoista.

### 2026-12-06 ilta (ohjattu ajo q0420: versio 0.4.20)
**Tehty:** asiakkaan 0.4.19-pelitestin (England, 12 bad-merkkiä) korjaukset: mutkan luotaus sivukaltevalla tiellä (bfadbc1), datatilan kohde eteenpäin (1b40f89), overtakes-raportti vasemmanpuoleinen liikenne (d45bd56), q77 ohitusten rohkeus (228b7b8), q78 kapea kohtaaminen hidastaen reunassa (50b0900, 8934a25), q82 datatilan kokeilutila p 0.2 + dataset v7 (de1ec4e). Codex-katselmoinnit ×3 → q86 korjaukset b6bfdfd (gap_front_skip vain paluukaistalla, hidas ohitus loppuu vasta oman perän ohi, A:n hidas ohitus ei estä pysäytystä mahtumattomalle B:lle — mahtuva B ei pysähdy, säilytetyn squeeze/slow-katon cap A:n kohdalle pick-vaihdossa, vanhentuneen gen:n kohtaaminen ei avaa näytettä). Versio 0.4.20 (7939475).
**Hyväksytyt riskit:** q82 #1 datatilan poisto kesken ajon jättää kokeilun päälle ajon loppuun · q82 #3 pysäytyksen vaihtuessa A→B explore-merkintä voi olla väärä · mahtuvan jonossa olevan B:n "ei pysäytystä" -haara ilman omaa yksikkötestiä (queuedMeeting-asetelmassa B ei osu hitaaseen kaistaan).
**Jäi:** pelitesti 0.4.20 ja PC-synkka (asiakkaan luvalla); jono 79, 80, 81, 83, 84, 85, 70, 71, 74a/d, 75b/c ym.

### 2026-12-06 (ohjattu ajo yo0419: versio 0.4.19)
**Tehty:** 69 kapean tien patti (ba822e0), 75a/b steer cap + kaasu pois ilmassa (9864624), 75c ohitus none pitää nopeuden (16ad88c; M.edge(v) tehty, ei kytketty), 76 datankeruutila (ab99cf6+4329bc4), 68b passShort opitaan ikäpadin alla (14fcc47), 73b/74 ohitusten abort/lead_braking/return_car + comfort-ramppi + behind ennen off-road (8c0f9a6, c671021), 73a/74c mutkan kaari tien tilasta + re-probe (057d126), 72 nopeussäätimen I-purku + kiihdytyslattia 0.35 (6661e54). Codex-katselmoinnit (4 kpl) + korjaukset 53a24b9, c586c4c. Versio 0.4.19 (CHANGELOG, README §14, acceptance-tests §0.4.19).
**Hyväksytyt riskit (katselmointi, ei korjattu):** A1 kova squeeze ei muuta narrowHug-linjaa · A5 kaksi vastaantulijaa + parked-luokan vaihto · B1 kiihdytyslattia myös paluu-/ohitushyväksynnässä · B4 steer cap hiusneulassa · B5 gear_drive-testin 0,2 s ikkuna · C1 tieltä takana liittyvä auto = behind · C2 none-katto voi estää paluun · C4 passShortYoung id:llä ilman gen · D7 automaattikäynnistys pausella.
**Jäi:** PC-synkka ja pelitesti (asiakkaan luvalla); airborne-massan luku pelissä varmistamatta; avoimet: 70, 71, 74a guard-tavoite, 74d, 75b vanha ikkuna hw_n 0, 75c reunan kytkentä, 62, 57A ym.

#### Jonon yksityiskohdat (siirretty HANDOFF.md:stä 6.12., sellaisenaan)
60 [x] 0cf4b5b `cost`-rivit 10 s välein (side veh/ge, driver, fps, osiot, lokin rivit/tavut). Vain mittaus.
51C [x] a0ac4c5 pass_back kaarevuusraja: vapaa vastaantulokaista tai ttc ≥ 3 s; back now/urgent välitön; katkeaa heti.
   pass_out mitattu < 4 m/s² kaikilla fps → ennallaan.
61 [x] 7383ef8 (0.4.17), pelivarmennus auki. Earth 5.12. lokissa 25826 ulottui lopulta 0,61 m omalle kaistalle.
   Ensimmäisen `R:blocked`-hylkäyksen säde osui staattiseen geometriaan. Tarkka osumakohta jäi vanhasta lokista auki.
   Kapea oikea linja kokeillaan ensin ja `blocked` käynnistää leveämmän linjan. Hylkäys lokittaa `hit.s/lat/h`.
   Samansuuntaisen seisovan auton pito ja valinta mittaavat saman korivälin. Testissä seisonta 2,30/2,48 s ja
   pienin sivuväli 0,85/1,20 m. Pelivarmennus samalla Earth-tieosuudella.
62 [~] mittausvaihe 40551b1 (spike-laskurit >8/16/33 ms osioittain, worst_frame+tagi, drive_* aliosiot); seuraavaksi pelidata → raskain pala. FPS (pelitesti 5.12. 21:20, cost-rivit): manual GE 71 fps → own 52 fps = +5,2 ms/frame = oma own_tick 5,2 ms
   keskimäärin (drive 3,65, lane_pass 0,62, evasion 0,44, window_build 0,44, constraint_solve 0,22). Piikit: evasion 82 ms,
   window_build 53, lane_pass 49, edge 35, constraint_solve 33 (1,9 % frameista > 66 ms). Seuraavaksi: drive-osion
   tarkempi jako (mikä 3,65 ms:sta), sitten suurin pala halvemmaksi. Otos lyhyt (~80 s, sis. jumin). 61:n jälkeen.
   PÄIVITYS (214819, 70 min omaa ajoa): own_tick ka. vain 0,76 ms, median FPS own 71,9 vs manual 61,8 (eri maisemat)
   → keskikustannus ei ole ongelma, 5,2 ms tuli jumin silmukasta. Ongelma = PIIKIT: frameista 1,9 % > 33 ms,
   0,19 % > 66 ms; max draw 170, window_build 149, lane_pass 123, evasion 93, constraint_solve 72 ms. Seuraavaksi:
   piikkien määrä per osio (ei vain max) + piikin konteksti, sitten raskaat palat usealle framelle / välimuistiin.
   A/B samalla tieosuudella (5 min käsi + 5 min oma) tarvitaan tuntuvan eron varmistukseen.
   0.4.17 (230019, 9 min omaa, vilkas liikenne): own_tick ka. 4,45 ms (drive 2,05, lane_pass 1,13, window_build 0,91),
   FPS own 41,9 / manual 37,4 (raskas kohta); piikit window_build 520 ms, draw 662 ms → liikenteessä kustannus kasvaa.
63 [x] 40551b1 (w_meet varjolokiin vwatch.lua, hand_meet-lähde, split lähteittäin 20 % val) (asiakas 5.12.) Käsikohtaamisten lokitus (L2b): asiakkaan omat kohtaamiset varjolokiin kuten käsiohitukset
   (nopeus, sivuväli, tien leveys, pysähtyikö, vastaantulijan leveys/nopeus) → brain/dataset `hand_meet`-lähde.
   Samalla korjaa datasetin train/val-jako (ai_meet 104/1357: yksi iso ryhmä valissa → ositus lähteittäin).
64 [x] 40551b1 (fearless_mark_good/_bad, M.mark main.lua, brain/dataset/marks.py) (asiakas 5.12.) Merkkinäppäin `fearless_mark` (actions/fearless.json + GE): painallus → `mark`-tapahtuma (aika, sijainti,
   tila, auto); brain/dataset liittää merkin edeltävään ~20 s:iin (asiakkaan hyvä/huono-arvio opetusdataksi). Pieni.
65 [x] b172405 offline: `python3 -m brain.acceptance.episodes <loki>` (syyt pass_back/guard/turn/…, --cap 30) (asiakas 5.12.) Jumien ja hidastusten syyepisodit: kun oma AI pysähtyy/hidastaa selvästi (tai vaurio), yksi
   `episode`-rivi: kuka jarrutti (lead/evade/meet/corner/turn/narrow/backoff/guard) + syy, kesto, lopputulos.
   → palkkion aikahinnat syittäin, ja pohja muiden tilanteiden opittaville näytteille (mutkat, väistöt, risteykset).
61B [x] c1d6a36 (0.4.17, pelivarmennus auki; hw 1.8 + no_way:ditch -tapaus ei varmistettu) (PELITESTI 5.12. 21:44, kuvakaappaus, sama loki ge_t 1529–1584+) Kapea hiekkatie (hw 2.5, DIRT_DUSTY) avoimella
   tasaisella kentällä: vastaantulija 25985 seisoo 6.9 m edessä d −1.18 (lev 1.97, ~0.1 m omalla puolella), molemmat
   odottavat. evade veh:25985 side R shoulder off 0.68 → reject `moved` (vown/evader commitOrReplan: ratkaisun lat
   autolla − ikkunan lat > COMMIT_LAT 0.3) + `Rs:edge` (edge_s 7.9, lat 4.62 > allow 4.41), yritys 66+; backoff skip
   `no_way:moved`. Pelin AI-autot ajoivat ohi kentän kautta. Ennen tätä kohtaaminen m9 kosketti (contact_dmg).
   Ehdotus: seisovalla autolla väistölinja saa alkaa autosta jyrkemmällä rampilla ryömintänopeudella (tai ensin
   peruutus), ja tasainen kenttä lasketaan pientareeksi pidemmälle. Codexille 61:n jälkeen (sama evader.lua).
66 [x] c1d6a36 (0.4.17, pelivarmennus auki; laukaisija todennäköisesti headingLost) (PELITESTI 5.12. ~21:53, sbr, beamng_earth_20261205_214819 ge_t 2014–2017.5) Itsepysähdys `lost_control` → parked
   ilman luistoa (beta ≤ 3°, yaw ≤ 0.5): hiusneulamutka (r 5 m, hw 5.7→1.6, asfaltti) 6 m:n päässä vastaantulija 25354 →
   line full→lane, maneuver lane_entry aim_jump 2.2 m, lat_peak 8.2, steer_rate 38; ohjaus kääntyi −0.19 → +0.7 ja
   kaasu 0.98 → suunta pois polulta → todennäköisesti VEH.headingLost (vown ~13360) väärä hälytys. Ehdotus: (a) ei
   linjan hyppyä lane-tilaan ttc < ~2 s hitaassa mutkassa (jarruta nykyisellä linjalla), (b) headingLost ei laukea, kun
   poikkeama johtuu omasta linjan uudelleenrakennuksesta, (c) jonon 35 toipuminen: pysähdyksen jälkeen jatko eikä parked.
   Ensimmäinen ajo samassa lokissa: kapea tie hw 1.8, 75 s seisonta kohtaamisissa (narrow_stop, evade edge, backoff
   no_way:ditch) → sama perhe kuin 61/61B.
67 [x] e9cd265 (soloSharpTurn: sokkomutka ilman liikennettä pitää koko tien kaaren; close/hold_max/band_miss → retry ≤ 2, 2. peruuttaa) (PELITESTI 0.4.17 5.12. ~23:01, sbr, beamng_earth_20261205_230019 ge_t 51–83 ja 118–120+) "Sharp turn does not fit":
   90° mutka (ei risteys) hw 3.8 → 2.6, kaistalinjan säde 2.45 m, auto tarvitsee need_r 5.07 (cNeed 2.07). turn probe
   → wide `probe ok` (kMax 0.2), mutta 83.08 `turn phase room turn_room close gap −0.92` → parked turn_room (ajo loppuu).
   Uusintakäynnistys 118: sama mutka, seisoo (v 0). Selvitä mitä `close`/gap −0.92 mittaa (vown ~4526, ~4970–4990, ~5378,
   TURN_HOLD_MAX_S) ja miksi hyväksytty leveä kaari ei kanna; tyhjällä tiellä koko leveys + hidas kaari, ei pysähdystä.
   Yksinajossa turn_room ei saa lopettaa ajoa (recover-tyyli: peruuta/yritä leveämmin).
68 [x] 04d6647 (0.4.18; c-raportti: asiakkaan puhtaista ohituksista AI hylkäisi sight 143, oncoming 93 → sight-tarve ~0.5–0.6×, ei muutettu) (asiakas 5.12.: "liian varovainen", 5 ohjauksen ottoa 20–35 m/s, loki 230019 ge_t 364/442/597/622/757) Ohitusten
   empiminen hitaan edellä ajavan takana (hw 3.0–3.3, kaksikaistainen): 9 min:ssa 20 ohitusaloitusta, vain 8 valmis,
   9 `back` (palasi taakse gap 9–13 m, 1–5 s aloituksesta), 2 abort. Odotus syittäin: sight 43 s, **rebuild 40 s**
   (suunnitelma hylätään joka ikkunan uudelleenrakennuksessa, ~2 s sykli prep→rebuild→prep), oncoming 25, window 17,
   horizon 17, gain 10, junction 6, validate 5, no_exit 5. Ehdotus: (a) rebuild ei hylkää ohitusta (suunnitelma
   uudelle ikkunalle samassa framessa), (b) selvitä `back`-syy (lokita laukaisija) ja estä turha paluu, (c) sight-/oncoming-
   marginaalit asiakkaan omista käsiohituksista (306/558 "too_cautious"). Codexille 67:n jälkeen.
69 [x] ba822e0 (PELITESTI 0.4.17 5.12. ~23:35, Italia/Liguria 44.4N 9.7E Earthissa, beamng_earth_20261205_233519, oma ~9 min,
   11 ohjauksen ottoa, aikaa menetetty 45 %; `brain.acceptance.episodes`) KAPEAN TIEN PATTITILANNE: hw 2.2–2.3 (tie ~4.5 m),
   vastaantulija pysähtyy omalle puolelleen d −1.1 (lev 2.0) 6–12 m eteen, oma narrow_stop (room 0, need 2.3) → molemmat
   seisovat ikuisesti (pelin AI ei peruuta; luokka → parked). evade reject `height` (kiviseinä/rinne reunassa),
   backoff `no_way:height` ×5. 12 guard-odotusta, 10 ohjauksen ottoa (ge_t 2107, 2169, 2190, 2246, 2279, 2329, 2606, 2651, 2678).
   ASIAKKAAN PÄÄTÖS 6.12.: patin purku = (1) ahtautuu ohi, jos fyysisesti mahtuu (rapsu sallittu), muuten (2) peruuttaa
   ajettua jälkeä pitkin lähimpään leveämpään kohtaan (D_MAX pidemmäksi, height-tarkistus peruutuslinjalle) ja odottaa siellä.
70 [ ] (sama loki) Vaurio 1.2 → 14.4: kaksi mutkakosketusta (ge_t 2241 +3.1, 2497–2499 +3.3) maltillisella nopeudella
   (10 ja 8 m/s, ei luistoa) → EI nopeusvika (asiakas: ei ajanut liian lujaa, tarkistettu) vaan linja liian lähellä muuria
   mutkassa (route/hw ei mitattu); loput pieniä kosketuksia kohtaamisissa/esteissä. Brief q69_71 osa 70.
71 [ ] (sama loki) `parked reason obstacle` ×3 (ge_t 2216, 2374, 2711): obstacle hit h 0.5–1 m lat ±1 → evade reject `long`
   → pysäköinti. Selvitä väärät esteet (muurin kulma, rinne?) vs oikeat; pitkä este ei saa lopettaa ajoa.
   (Samassa lokissa turn_room-pysäköinnit ×2 = 67, korjattu mainissa e9cd265.)
   (Asiakas 6.12.: Italian alueella Earthin tieverkko osin viallinen — isoja kuoppia, seiniä tiellä → 70/71 osin karttavikoja, vrt. 56.)
73 [ ] (0.4.18-loki 003251, bolide, Englanti 52.46N −2.13E) asiakkaan bad-merkit ×7: (a) 1006/1023/1044 `parked turn_room`
   samassa jyrkässä mutkassa (k 0.27 > kMax 0.19, room 1.43 < cNeed 2.09, turn_room height/step, vastaantulijat → corner_wait);
   ASIAKAS: mutkat EIVÄT olleet ahtaita eikä kanttikiviriskiä → tila-arvio väärä (k/env/height), ei oikea tilanpuute;
   (a) DIAGNOOSI (senior tarkisti geometrian): path.lua ~479/499-504 vertaa apexOffsetia (säteittäinen etäisyys kärjestä
   puolittajaa pitkin) sivuttaisrajaan c = hwMin − inset → tien kaari ~1.4× liian tiukka (R 3.78 vs oikea ~5.2, k 0.27 > G0
   0.206 → turnStopS → probe height/step → vown ~5612 turnEnd → park). KORJAUS: cB = c / max(cos(ath/2), 0.5) vain kolmessa
   kaarivertailussa (lokit crn.c ennallaan, junction-haara ennallaan); testit test_path ~950-993, test_vown_turn (hw 3 ei
   pysäkkiä, hw 2.0 yhä park). Lisäksi turn room -eventtiin probe res.at (s, rivi, dz, zRef) — height/step syy todistamatta.
   Vaikuttaa kaikkiin mutkiin (löysempi R → nopeampi) → Codex-katselmointi.
   (b) 680.1 aloitettu ohitus abort `rebuild` + täysjarru 25 m/s; 769.7 bold-ohitus abort oncoming 0.69 s jälkeen;
   (c) 660–664 jarrutus 46→29 m/s hitaan (vl ~0–5) auton takia 372 m päässä; no_ground/sight/moved-hylkäykset. Good-merkki 560.7
   = onnistunut bold-ohitus 20→52 m/s. Sonnet-analyysit (a) ja (b+c) käynnissä 6.12. ~01:00.
   (b+c) DIAGNOOSI (senior tarkisti koodin): 1) vown.lua:13228 ennen jakajaa abort `rebuild` pelkästä driftistä (> PASS_DRIFT 2)
   — 68 korjasi vain crossed-haaran (~13325) → käytä samaa PS.endOn-testiä, abort vain jos exit oikeasti sulkeutuu;
   2) 660: uusi lead 372 m päässä vl 0.01 (spawn, nopeus ramppaa 0→14) → leadStop seinänä, comfortFilter (~1970) ei avaa
   rampia koska comfortV asetettiin kun lead ei vielä 'moving' → jarru 8–10 m/s² 2.5 s; korjaus st.comfortMoving-lippu;
   pass prep nuoresta trackista (< ~1.5 s) suunnittelee vL 4.84:llä → +151 m kasvu; 3) 769 abort 'oncoming' oli oikea
   (respawn samaan suuntaan), nimeä 'return_car'; 4) no_ground ajoittain (edge.lua:569 tienvarren raycast-huti), sight
   konservatiivinen (blk 7 m vasemmalla R 1.5 km kaarteessa). TEE 68b:n jälkeen (sama pass-koodi).
76 [ ] (asiakas 6.12.) DATAKERUUTILA: AI ei lopeta ajoa (varsinkaan väärästä esteestä/ongelmasta) vaan jatkaa ja palaa
   reitille; rikkoutunut/jumissa auto → BeamNGn recovery/reset ja jatko. Suunnitelma (senior): park-syyt (turn_room,
   obstacle, narrow, off_road…) → odota ~5 s → uusi yritys (re-probe/backoff/reitti uudelleen tai uusi kohde) → jos yhä jumissa
   ~20–30 s tai vaurio estää ajon (ei liiku kaasulla, isot vauriot) → recovery viimeiseen hyvään tiepisteeseen (+korjaus) ja
   uusi ajo. Jokainen tapahtuma lokiin (`data_recover` syy, vaurio, kesto); dataset jättää recovery-ikkunat pois ja merkitsee
   pysähdysten syyt. GE main.lua ajonohjaus + vown park-polku. ASIAKAS 6.12.: näppäin + asetus (oletus pois).
74 [ ] (loki 20261206_005702, scintilla, Englannin kaupunki; asiakkaan bad ×5) Sonnet-analyysi:
   a) 405–410 jarru 36→2 m/s = lead-follow (24612, 19 m/s): guard.lua:897 lead-seinän sisällä profiilin tavoite 0.1–0.8
      eikä leadin nopeus → yliampuva täysjarru; sama perhe kuin comfort-ramppi (73b-2). Negatiiviset sIn-cross-tapahtumat
      ovat takana tulevia autoja (traffic.lua:485 onRoad-testi ennen behind-testiä :493) — eivät jarruta, vain kohinaa.
   b) 466.4 bold-start lead jarrutti −5 m/s² → validate 0.09 s myöhemmin; estä start kun VEH.leadBraking(id).
   c) 228.5 turn_room park: room 0 (hw-merkki 1.2 m solmuissa 3.8–4 m keskellä) + probe height → turnEnd; EI apex-bugi.
      Rejected-record + seisova auto → tien kaari/recover eikä park.
      Myös 1220.3 (valvomaton UK-ajo): turn room 0.02 (hw ≈ inset), wide-kaari löytyi mutta `close`/`band_miss` ×2 → park,
      auto seisoi ~17 min (1220→2234) → juuri 76 datatilan tapaus. Valvomaton osa muuten ilman kolareita.
   d) 147 jonossa seisovat autot + oikeat esteparit (±1.3 m, chicane/pollarit); evade-plan pudotetaan joka uudella
      nearer-osumalla (ids 5,4,6,7,13 6 s:ssa) → pidä plan samassa klusterissa (~3 m). 382 vastaantulijavirta + reunatarkistukset;
      edge 3.92 vs allow 3.9 (2 cm) → marginaali/hystereesi.
75 [ ] (sama loki 005702) AI-kolarit (Sonnet-analyysi; ei törmäyksiä toisiin autoihin):
   a) 169.5 töyssyhyppy 29 m/s (az +41, lrn airborne, kaasu 0.8 ilmassa) → katkaise kaasu airbornessa (vown ~3830-3870);
      myöhemmin opi töyssyt (az > 8 m/s² v > 20). Kartta-asia, matala prioriteetti.
   b) 281.9 AUTO ROMUTTUI: ikkunan vaihto 280.469 snap_why start, hw_n 0, risteyssolmu katosi → reitti alkaa autosta,
      ratti täysissä 0.8 s (kCmd 0.198) mutta lim none ja kaasu 0.74 → 5.8→12 m/s, beta −5.9, recover 0 (vain probing-
      mutkassa vown 1315-1355) → tieltä ulos. KORJAUS: driveStep |steer| ≥ 0.95 ja |kCmd|v² > 0.9·lat → vPlan ≤
      sqrt(0.8·lat/|kCmd|), probingista riippumatta; lisäksi pidä vanha ikkuna kun uusi 'line' hw_n 0 kadottaa risteyssolmun.
   c) 362.7 ohituksessa 36 m/s sivuluisu tien reunaan: valinta none/way stop mutta profiili kiihdytti 37 m/s (> vE 30);
      ohituslinjan raja jättää 0.35 m reunaan (pass.lua:452-455 M.edge, line.lua:207) → nopeusriippuvainen reuna
      (TRACK_FLOOR + 0.02·max(0, v−20)) + ohitusnopeus ≤ vE kun linja reunarajalla / noneWay stop.
72 [x] 6661e54 (ks. Työn alla) (asiakas 6.12.) Italian teillä liian hiljaa vs Suomen maantiet. Italia v_med 11.9 vs 24.4; lim none 63 % mutta osakaasu 71 %
   (Suomi täysi 58 %). Eri auto (spz_hl2_junker vs sbr). DIAGNOOSI (Sonnet + senior tarkisti learn-tapahtumat):
   a) junkerin opittu profiili romahti: Italiassa 18 leikkausta, 0 nostoa (accel power_slide ×6 0.57→0.15, lat slide_lost ×5
      →0.17, brake ×6); nostot estyvät (lrn unsteady/slope), grip.lua:58 K_FLOOR 0.15, :621-624 LOSS_CUT; effective() levittää
      leikkauksen ylempiin bineihin; profiili tallentuu → PC:n junker-profiili nyt matala. Suomi: 25 nostoa.
   b) suunniteltu kiihtyvyys ei toteudu: lim none, ap 1.5 mutta kaasu 0.14 (pitäisi ~0.38) → nopeussäätimen I-termi ~−0.9
      (control.lua 249-300; päätelty, ei lokattu); passFull nollaa I:n vain ohituksessa (vown ~3880, ~11686).
   Ehdotus: (1) I ≥ 0 kun lim none ja aFF > 0 eikä hold/lift; (2) K_FLOOR ~0.35 ja/tai power_slide ei leikkaa accelia kun TCS
   hoitaa luistoa; (3) nostot myös rinteessä/epätasaisella; (4) lokiin st.long.I + aCmd. Italian kuopat voivat tehdä vääriä
   slide_lost-leikkauksia (vrt. env-tagi 56). Romuauto oikeasti ~1.7× heikompi 10–20 m/s; tie mutkaisempi — osa hitaudesta oikeaa.
68b [x] 14fcc47 (ks. Työn alla). 0.4.18-loki 20261206_003251: `pass skip why rebuild` yhä 19× (movedWindow true); asiakkaan bad-merkit 375.5/410.6
   juuri ohitusjahkailussa (myös evade `empty` hw_r 2.03). Mark-näppäimet toimivat (good 1, bad 3).
   DIAGNOOSI (Sonnet, senior tarkisti koodin): 04d6647 toimii, koordinaatit oikein; hylkäys = ohitussuunnitelman oma kasvu
   (+6/+21 m) jota age-pad ei kata. KORJAUS vown.lua ~12425: passShort opitaan vain kun agePad ≥ PASS_PAD_MAX (30) →
   poista se ehto (samePass riittää), short = min(MAX, max(prev, pad + sEnd − sBack + TOL − agePad)), tallenna vain > 0.
   Testi test_vown_pass.lua R1-kopio (~l.622) oletus-PASS_PAD_MAX:lla, lead 14 m/s, sEnd += pad + 6.3 → ≤ 2 hylkäystä, short ≈ 8.3.
   Erikseen: `empty` 3–5 cm ohi kapeikossa (cons.lua:526-531, line.lua:207 NARROW_EDGE_MARGIN). TEE 69:n jälkeen (sama tiedosto).
   YRITYS 6.12. ~01:20 (Sonnet): ehdon poisto + testi → 3 regressiota (PD 802 brakes, 0.4.8 A1 oncoming respawned, G1b):
   iso opittu short (9.7–36 m) aloittaa ohituksen liian aikaisin. EI commitoitu; patch docs/patches/q68b_passshort_wip.patch.
   → Codex-konsultaatio 02:31 jälkeen (rajaa opittava lisä? vain pieni ylitys? leadBraking?).
57A [ ] Risteyksen suun huone: narrowSpan/narrowRoom lukee reitin keskiarvo-hw:n; junctionCut vain ei-lane-ikkunassa ja
   L3B_CUT=false. Ehdotus: `p.junction`-näytteillä raja leveämmäksi min(mxL/mxR yli hw, CUT_MAX), kun cornerClear todistaa.
59 [ ] (matala) ~300 km/h katto · 56 [ ] Earth-tien latausvirheiden kolarit → `env` · 54/38 [ ] risteykset tiukkoja
47 [ ] 0.4.12–0.4.14 pelitestit · 49 [~] neuroverkkopolku · 43 [~] meet_free_gap varjosta käyttöön pelidatan jälkeen
35 [ ] pyörähdyksestä toipuminen · 34 oppimissuunnitelma · 27/33 0.4.8 · 32/29/30/31 myöhemmin

### 2026-12-05 ilta (61)
- Seisovan auton kierto omalla kaistalla ja leveämpi uusi luotaus ensimmäisen linjan estyessä. Hylkäys lokittaa lähimmän sädeosuman.
- Pitoväli ja uudelleenvalinta käyttävät samaa korigeometriaa seisovalle samansuuntaiselle autolle.
- Lua 2273/0, kohdennettu 240/0. Earth-pelivarmennus auki, muutokset työpuussa.

### 2026-12-05 ilta (60 profilointi, 51C, GitHub-julkaisu)
**Tehty:** 60 `cost`-rivit 10 s välein GE- ja auton VM:stä (fps, osioiden ms, lokin rivit/tavut) + `python3 -m brain.acceptance.cost` (Codex, 0cf4b5b); 51C rauhallinen ohituksen paluu kaarevuusrajalla myös ilman vastaantulijaa, kiireellinen paluu välitön (Codex, a0ac4c5; 60 fps 3,7 → 2,8 m/s²); GPL-3.0 + polkujen siivous (e6a4ed6); julkaisu GitHubiin snapshotina. Koko Lua 2268/0, Python 131 OK.
**Jäi:** PC-synkkaus ja pelitesti (cost-raportista FPS-syy); 57A, 56, 54/38.
### 2026-12-05 iltapäivä (0.4.15: asiakkaan 0.4.14-havainnot)
**Tehty:** 55 piennartoleranssi (Codex, ceb09b2), 57B risteysjumin peruutusyritys (Sonnet, 3108e33), 53 nopean auton kohtaamiskatto 0,6–0,8 m ramppi + hystereesi + narrowStop 0,1 m (Codex, eed8a5d), 51B loiva kaistalle siirtyminen kaarevuusrajalla (Codex, 4dd154c; ensimmäinen tähtäyspisteblendi jyrkensi 60 fps:llä 4,3 → 5,9 m/s², korjattu 2,8:aan), versio 0.4.15 + README. Koko Lua 2254/0, Python OK.
**Jäi:** synkkaus PC:lle asiakkaan luvalla ja pelitesti; 51C, 57A, 60, 56.

### 2026-12-05 (0.4.14: Earth-rebase- ja sammumiskorjaukset)
**Tehty:** Versio 0.4.14 ja testien versio-odotukset päivitetty. README:ssä Earth-yhteensopivuus, säälokitus, ajon katkeamisen ja Junkerin sammumisen korjaukset sekä hyväksymistesti.
**Jäi:** pelitesti 0.4.14:llä.

### 2026-12-05 (BeamNG.Earth 1.11.0 ja säälokitus)
**Tehty:** Earth 1.11.0 (API 1.13) tarkistettu: yhteensopiva, PC:llä 4.12. alkaen (docs/api-notes.md 11c, 4c2914e). Sää
lokitetaan `wx`-tapahtumana (ajon alussa + muutoksissa, `on = 0` = pois) ja aineistoon `wx_*`-sarakkeet (c47db0b, Sonnet High).
**Jäi:** synkka PC:lle (asiakas päättää); asiakas on pitänyt sään pois päältä.

### 2026-12-05 (ajo kaahari-0413 s4–s6: päätösloki, aineistonrakentaja, näytetarve)
**Tehty:** Päätösloki v1 (fca6b11 ohitukset `dec`/`dec_out`, 3d5edbb kohtaamiset `dec` kind meet + `meet_sample.did`;
toteutus Codex, katselmointi seniori; skeema docs/nn-research.md §5 kohta 3). Aineistonrakentaja `brain/dataset/`
(5a7cd15, Sonnet High): 5.12. loki → 20 hand_pass (13 puhdasta, 6 too_cautious) + 2 hand_skip, 0 AI-riviä.
Tehtävä 6: ei mallia, data liian pieni; näytetarve kirjattu (36e43bb, §5 kohta 6): 4–6 noin 30 min sessiota
0.4.13:lla, ≥ 3 autoa. Validaattori: Python 121 OK, Lua 2211/0 (3d5edbb, ei Lua-muutoksia sen jälkeen).
**Jäi:** pelisessiot 0.4.13:lla dataa varten. Asiakkaan luvalla ("Kyllä, synkkaa") 0.4.13 synkattu PC:lle 5.12. (9 tiedostoa, checksum-tarkistus 0 eroa, PC:llä 0.4.13).

### 2026-12-05 (ajo kaahari-0413 s3: versio 0.4.13)
**Tehty:** Versio 0.4.13 (main.lua/link.lua/log.lua + testit): 0.4.12-pelitestin pysähdyskorjaukset (f885383, f32d2c0, katselmointikorjaukset 18f54b8, 11a57ef, a5d5a89), roikkumisen hinta ja needless_stop (62a2241). README: versiokappale, hyväksymistesti 0.4.13, muutoshistoria. Koko Lua-sarja ja Python-testit: Lua 2204/0, Python 105 OK.
**Jäi:** synkka PC:lle odottaa asiakkaan lupaa; pelitesti 0.4.13:lla.

### 2026-12-05 (ajo kaahari-0413 s2: pysähdyskorjausten katselmointi, roikkumisen hinta)
**Tehty:** 0.4.12-pelitestin (5.12.) pysähdysten juurisyyt A–D korjattu (f885383 narrowRoom blockCorr, f32d2c0
seurannan p95). Codex-katselmointi löysi 1 kriittisen + 2 vakavaa; kolme korjauskierrosta (18f54b8, 11a57ef, a5d5a89),
Codex tarkisti jokaisen; periaate: kapean tien pysähdys joss todellinen fyysinen väli (reunakivet, saareke,
vastaantulijan kylki) < tarve. 62a2241: takana roikkumisen hinta 2 s ilmaista + 0,5 s/s, `needless_stop` meets-raporttiin
(5.12. loki: AI 6, käsi 0). **Jäi:** needless_stop ge_t 869–877 ja 1224 analysoimatta; pelitesti 0.4.13:lla.

### 2026-12-04 (ajo kaahari-tune: itsesäätö (c) ja 0.4.12)
**Tehtävä:** kohtaamisen varakattokorjaus (juurisyy: `laneCapsStep` ohitti `meetBodyGap`-mittauksen, kun autolle oli `st.meetLane`-tietue); itsesäätö (c) GE-puoli (Sonnet High) ja ajopuoli (Codex-toteutus, Opus-katselmointi); Codexin uusintakatselmointi 327028d:stä: 2 Major-löydöstä (vanhentunut vapautus, sukupolvi), Opus korjasi; versio 0.4.12.
Codexin katselmointi korjauksista → 2 lisäkorjausta (98fd2dc: respawnin gen, vanha laneMeet väistön aikana); rinnakkaisajuri
`tools/run_lua_tests.sh` (koko sarja ~9 min, ennen 40–70 min). Lua 2188/0, Python 96 OK.
**Jäi:** 0.4.12:n pelitesti (ei synkattu); Codexin löydökset 3–5 (parked-luokitus nokikkain, probe-katto, hwN) pelitestiin.
### 2026-12-04 (0.4.11: pelitestin 0.4.10 analyysi ja korjaukset)
**Tehty:** 4.12. illan 0.4.10-ajon analyysi (AI 3,5 min + varjo 6 min). Kolme korjausta: kohtaamisen käytävä (a32904f),
paluuraon jarrutus (66232eb), ohituksen päätösaika (db2dc4f); Opus-katselmointi ilman löydöksiä. Itsesäädön suunnitelma luonnoksena.
**Jäi:** koko sarja, versio 0.4.11 koodiin, synkka PC:lle, itsesäädön kritiikki ja toteutus.
### 2026-12-04 (ajo kaahari-fix0410: 0.4.10 korjauserä)
**Tehty:** paketit A ilmoitus+versio, B seisova jono, C kapeat kohtaamiset + meet_sample (4 korjauskierrosta,
veh_guard-vapautus rajattu), D jyrkkä käännös (kaistatilan leveä kaari + L3b pois), E esteen pysähdys (Codex-diagnoosi),
F meets-raportti; kaikki mainissa.
**Jäi:** pelitesti 0.4.10, L3b + kaistatilan leveä kaari (Jono 38), Codex-uusinta C:n viimeiselle kierrokselle.
### 2026-12-04 (ajo kaahari-learn s3–s6: L4a ja L3a mainiin)
**Tehty:** L4a c8d912d; L3a 9ba35fa merge (levennys vain GE:n todistamalle samalle maaston groundmodelille + vehicle
ray survey; Codex KRIITTINEN katselmointi → korjauskierrokset A–D; Lua 2108/0, Python 84/84; koko sarja ~38 min).
**Jäi:** L3b risteyskulma, pelitesti 0.4.9.
### 2026-12-04 (ajo kaahari-learn s1–s2: L1 mainiin)
**Tehty:** L1 = kolme haaraa mainiin (9fad370 pisteytys `brain/acceptance/score.py`, 1fb7758 kiihtyvyyskäyrä profiiliin,
d389a31 `opp`-loki). Codex-katselmointi koko L1:stä: 1 kriittinen (power-kenttä saattoi kaataa profiilin oletuksiin
yli 8192 tavun) + 7 vakavaa → korjattu 32d7b91 (Python: simulaatiokello, virheelliset rivit, läheltä piti `near_n`,
spins tuntematon, avoin opp-jakso tuntematon, luiston alku) ja d74771b (Lua: power sovitetaan/pudotetaan, opp-ajat
ensimmäiseltä ehdokasruudulta, jakajan katoaminen = leave `nodiv`, unohda nollaa käyrän, tallennus 5 s välein).
Jälkikatselmointi: Ctrl+R kesken ajon hukkasi ≤ 5 s näytteet → `powerFlush` vdriven onSerializessa.
**Jäi:** L4a mutkien varjoloki, L3 tieleveys.
### 2026-11-29–30 (0.4.7 pelitesti, 0.4.8 mainiin, ajo kaahari-047 s1–s6)
**Tehty:** 0.4.7 synkattu PC:lle ja ajettu (29.11. 23:09–23:21 + varjo: AI olisi yrittänyt 5/20). 0.4.8 = fix A (23:15:
kova paluu, seisova pako), int3 (kaistaton paluu), M4, fix B (POWER_V, vUnk), fix C (entry-ramppi), Codex-kierrokset →
fix D (C1, M1, M3, M4, m1), E (paon seuraajamalli), F (jarruttava/vaihtuva johtaja, wishProf), G (ei 0,7-katkaisua,
pidätys ennen keskiviivaa). Versio 7f12ffe, README f14ae08. Suite @ef5dbf2 1999/0, Python 45/45.
**Jäi:** asiakkaan synkkalupa ja hyväksymistesti (README 0.4.8), M2 (0,3 s full-linja), elävän gap-paluun kova jarru
(Jono 32), tiheä nopea virta pitää vastakaistalla, myöhäinen pidätys nopeassa lähdössä.
### 2026-11-29 (0.4.6 mainiin, ajo kaahari-046 s1–s4)
**Tehty:** meet-046 + meet2-046 (hiekkatien kohtaamiset, 3e00fd7), pass-046 (T/B/G, ohitusketjun viat, päätösviive
1,12 → 0,23 s, Codex-korjaukset L1–L3, d9322ab), docs 0.4.6 (85f4c5e, ded3e00, c7f32fa → 6e496e3). Main: Lua 1846/0,
Python 45/45. Osuusmalli 21/48 = 44 % asiakkaan ≥ 3 s ohituksista (0.4.5: 9/48). Asiakkaan luvalla ("Kyllä, synkkaa")
synkattu PC:lle 29.11. (tarkistus 0 eroa, PC:llä 0.4.6).
**Jäi:** asiakkaan hyväksymistesti pelissä (README 0.4.6), 90 % tavoite (R/S/A, Jono 24b), lähestyminen 60–80 m:ssä
0,8 s, nokkakolari ryhmäohituksessa (22), bastion narrow_stop (25), heikkojarruinen ABS-auto (21).
### 2026-11-29 (0.4.5 mainiin, ajo kaahari-045 s1–s5)
**Tehty:** PC ohitusrohkeus (eb356a4), PE sähköauto/risteys/tienreuna/luisto (a77eea6), PF liikennesaarekkeen merkki
ja ABS:ton jarrutus (916360c), PG jyrkkä risteys (06ae6ee), PD paluu letkan väliin + Codex-kierrokset 1–2 (9fbe2d7,
4747c47 `VEH.gapRoom`), docs 0.4.5 + README hyväksymistesti ja tunnetut rajat (f348782). Main f348782: Lua 1820/0,
Python 45/45. Asiakkaan luvalla ("Kyllä, synkkaa") synkattu PC:lle 29.11. (20 tiedostoa, tarkistus 0 eroa, PC:llä 0.4.5).
**Jäi:** asiakkaan hyväksymistesti pelissä (README 0.4.5),
nokkakolari ryhmäohituksessa (Jono 22), heikkojarruinen ABS-auto (21), slipLimit-jarrutus (PH).
### 2026-11-28 (0.4.4 integ-044 mainiin, ajo kaahari-044 s9)
**Tehty:** P1l (a2d9343 vanha rata pala kerrallaan, 3b052ba lukemahypoteesi H:n yli, 60db2cb peruutuksen 12 m laatikko),
P1m (4dec02d lukema omaa vektoria pitkin, seisovan leveys), P1n (e1df64b STILL_V kohinaraja, kulma ennusteesta);
Codex D/E/F; merge --no-ff integ-044 → main c85f16f; README 0.4.4 tunnetut rajat (vahti, peruutus). Suitet: e1df64b
1738/0, Python 45 OK.
**Jäi:** asiakkaan hyväksymistesti pelissä (README 0.4.4 kohdat 1–10); vahdin porrastettu jarrutus kaukaisille uhille.
### 2026-11-28 (0.4.3 respawn-malli rohkeaksi)
**Tehty:** asiakkaan valinta: fearless `spawnV0` 13 → 0,5 (style.lua), reserve.lua:n oletus pysyy 13:ssa tyylille ilman
avainta; test_reserve ja test_vown_pass_fit (c) oletusmallille (c: alku 1,02 s, varovainen 13,93 s tulostetaan);
README (tunnettu raja, ohitus, hyväksymistestin kohta 2).
**Jäi:** PC-synkka, asiakkaan hyväksymistesti pelissä.
### 2026-11-28 (0.4.3 5e/5f mainiin, ajo kaahari-043 s11)
**Tehty:** traffic kierros 3 (990f667) yhdistettyyn haaraan `traffic-int` (a9edb86, konflikti laneCapsStepissä
ratkaistu, 1577/0); Codex-uusinta 3 → kierros 4 (6 korjausta, f47e940, 1584/0) → Codex 4 → kierros 5 (yhdistetty
pysäköityjen varaus, 8446c31) → Codex 5 → kierros 6 (resFront geometrialla + kahden puolileveyden marginaali,
8917f64, 057be0a; 1586/0). Main: `merge --no-ff traffic-int` cd5a4cc, suite 1586/0, Python 37 OK; README
liikennetiedon häiriöt + tunnetut rajat (3e98378).
**Jäi:** PC-synkka (PC ei vastannut 05:3x), respawn-mallin tuotepäätös, asiakkaan hyväksymistesti pelissä.
### 2026-11-28 (0.4.3 5j-A, 5e/5f-integraatio, README, ajo kaahari-043 s10)
**Tehty:** 5j-A mergattu (e2e6a49; merge-kopio 1537/1 → ainoa FAIL JIT-bittitesti, korjattu c2bdb32; Codex-uusinta 3:
A, B, C(a) ok, C(b) < 25 m häntä hyväksytty). 5e/5f alasessiosta: oma suite 1509/0; Codex-uusinta: 2 Critical + 2
Serious auki → kierros 3 alasessiolle. Kolmitie-kopio (main+5j-A+5e/5f) 1570/1 → integraatiokorjaus 89537f9
(traffic-int, 1571/0). README 0.4.3 (1228bd6).
**Jäi:** 5e/5f kierros 3 + Codex-uusinta + merge, respawn-mallin tuotepäätös, PC-synkka, VALMIS.

### 2026-11-27 (0.4.3 5b tiukat mutkat, ajo kaahari-043 s4)
**Tehty:** M:n cherry-pickit (ddf225b, d32f1b1) + lateraalipriorin häivytys 20→30 m/s, jarrupriori vain mutkaan,
ei prioria irtopinnoilla, ankkurin takapito (line jump B), 5a-saumatesti kahtena (ilman prioria 0,5; priorilla
0,6, mitattu 0,52 = aito jarrutus 55° mutkaan). Codex 5 Serious + 1 Minor korjattu, uusinta puhdas. Suite mainilla
ks. HANDOFF. Merge 0904fab.
**Jäi:** L3 BOUND_SLOPE-hävikin mittaus, 5c kaaret kulmiin + risteysleveys + LOST_HEADING, 5d lane mode room,
hyväksymistestiohje.

### 2026-11-27 (0.4.3 5a ikkunasaumat, ajo kaahari-043 s3)
**Tehty:** ikkunan takaosa (GE:n suora jatke BACK 10 m) liitetään vanhaan raakareittiin (`WIN.joinBack`, vownin
`VEH.backJoin` ennen routeFadea), kun vanha reitti auton kohdalla on > 0,5 m jatkeesta tai takaosalla on yksittäinen
> 35° solmumutka; snapped-reitti pysyy snapped 15 m ketjuun asti (hystereesi). Replay ge 1146.18 k 0,197 → 0,021
(v 4,8 → 14,8 m/s), syn8 4,7 → 10,4. Codex 1 Serious (silmukkareitti) + 3 Minor korjattu 4694c69, uusinta puhdas.
Merge 8762d5a.
**Jäi:** 5b M (matalan nopeuden lat-raja), 5c kaaret kulmiin, 5d lane mode room, hyväksymistestiohje.
### 2026-11-27 (0.4.3 C2 + Q/Q2, ajo kaahari-043 s2)
**Tehty:** C2 (reunakivet/ojat/portaat rajaavat tien oman tilan; kasvon paikannus, cross-fall ei ole porras, tracking
nopeuden mukaan, start-probe face-budjetti, rawFrame; Codex 3 Serious korjattu 8efe1fe) → merge 35a6efe. Q/Q2 (rohkea
ohittaja: passSideGap kaikkiin, pass wanted + sight/window hold, passDividerT 0,3, aloitus ajettavalla profiililla,
passOut; 15/18 tyhjän tien tapausta alkaa ~1,1 s; Codex 1 Serious + 1 Minor korjattu 0b6cd77/a504ccc) → merge 47d8e74.
Main 1416/0, Python 37 OK. Ei PC-synkkaa (PC pois).
**Jäi:** jatkopaketit 5a-d (ikkunasaumat, M, kaaret, lane mode room), hyväksymistestiohje. Myöhemmin: classifyn
nostettu keskikohta, per-frame face catch-up, pysähtyvä ohitettava kesken ohituksen (leveämpi linja), hw 4.5 vL 16 age pad.
### 2026-11-25 (0.4.2 tehtävä 10, ajo v042-hiekka s7)
**Tehty:** MOD_VERSION 0.4.2 (cd004b2), README muutoshistoria/rajoitteet/hyväksymistesti (b1ecd3f). Codex-katselmointi
koko 0.4.2:lle → 4 vakavaa, kaikki korjattu regressiotestein (970308e, 3c23c39, eb6e10a, 3c33ea6; briiffi
`docs/briefs/v0.4.2-10-review-fixes.md`), Codex-uusinta puhdas. Lua 1221/1221, Python OK, integraatiovälit ennallaan.
**Jäi:** synkka PC:lle (PC ei vastannut), asiakkaan hyväksymistesti 0.4.2.
### 2026-11-25 (0.4.2 tehtävä 9e, ajo v042-hiekka s6)
**Tehty:** vastakaistalle pysähtyminen pysäköidyn kierron jälkeen jäljitetty (toistuu 25 fps:ssä) ja korjattu (8bf2eae):
riittämätön `lane_slow` ohitetaan yli jakajan. Testit: `test_vown_parked` 6b (kaatuu HEADissa), mutkatestiin aito vcap,
integraatio 25 fps. Lua 1217/1217, Python OK, integraatiovälit ennallaan.
**Jäi:** 10. Myöhemmäksi: ohitus liian läheltä johtoautoa ei mahdu (briiffi `docs/briefs/v0.4.2-9e-pass-gap.md`).
### 2026-11-25 (0.4.2 tehtävä 9b, ajo v042-hiekka s5)
**Tehty:** kapea kohtaaminen ja tieltä pois (suunnitelma + Codex-kritiikki `docs/v0.4.2-meet-plan.md`): B1 kaistarajat
kaksisuuntaiseksi oletetulla tiellä ilman kaistamääriä + pysähdys omaan reunaan (3ed2248) ja vartijan silmukkakorjaus
(e31c2e5); B2 pysähtynyt vastaantulija ohi luodatun pientareen kautta ≤ 2,5 m (c531bf8); B3 liikkuva kohtaaminen
maaluodatulla kaistaleella vauhdissa (8f2c79d, 90f82bd). Lua 1215/1215, integraatio ennallaan.
**Jäi:** 9e, 10 (Codex-katselmointi kattaa B3:n kaistaleen hyväksynnän).
### 2026-11-24 (0.4.1, pelitestin aikana)
**Tehty:** pitokorjaus loss_low (ca7e681, synkattu kesken testin), 0.4.1: kaistalle tulon soft start, linjasolverin
kattoviimeistely (Codex-konsultaatio), ohituksen jakaja-aika lähestyttäessä, pysäköidyn osumatarkistus korin laatikolla,
probe per ikkuna, blocked-recordin uusinta; Codex-katselmointi 5 havaintoa + uusinta korjattu; versio 0.4.1, synkka.
**Jäi:** 0.4.2-löydökset (linjan hypyt hiekalla, polkimien heilunta, hallittu luisu, kapea kohtaaminen/tieltä pois).
### 2026-11-24 (0.4.0 tehtävä 10.7, ajo v035-pito s28)
**Tehty:** versio 0.4.0, README (0.4.0-kuvaus, rajoitteet, hyväksymistesti 0–8, muutoshistoria), Codex-katselmointi (6 havaintoa) ja korjaukset neljällä Opus-agentilla (A, B1, B2, C1), integraatioregression korjaus.  **Jäi:** pelitestit (asiakas), kaistalle paluun taite (jono).

### 2026-11-24 (0.4.0 tehtävä 10.6, ajo v035-pito s27)
**Tehty:** briiffi `docs/briefs/v0.4-task6-brief.md`, kolme Opus-agenttia (A puhdas, B vown, C integraatio), `fearless/cross`, vown-kytkentä, `vdraw`-liikenne, `traffic`-lokin `mode`, vahdin pyyhkäisyn ohitus, `traffic_on`-poisto, testit `test_cross`, `test_vown_cross`, `test_vown_integration` (+32); Lua 1131/1131, Python 23 OK.  **Jäi:** 10.7 viimeistely.

### 2026-11-24 (0.4.0 tehtävä 10.5, ajo v035-pito s26)
**Tehty:** briiffi `docs/briefs/v0.4-task5-brief.md`, seitsemän Opus-agenttia (viestikapulat B1–B5), `fearless/pass`, vown-kytkentä, risteysmerkinnät, harjan näkyvyys, `none`-aukon korjaus, testit `test_pass`, `test_vown_pass` (+33); Lua 1099/1099, Python 23 OK.  **Jäi:** 10.6 risteävät + integraatio.

### 2026-11-24 (0.4.0 tehtävä 10.4, ajo v035-pito s25)
**Tehty:** briiffi `docs/briefs/v0.4-task4-brief.md`, kolme Opus-agenttia (viestikapula B1), `fearless/parked`, `fearless/reserve`, evader `accept`/`retry`, `leadStop` skip, vown-kytkentä, testit `test_parked`, `test_reserve`, `test_vown_parked` (+33); Lua 1066/1066, Python 23 OK.  **Jäi:** 10.5 ohitus.

### 2026-11-24 (0.4.0 tehtävä 10.3, ajo v035-pito s24)
**Tehty:** briiffi `docs/briefs/v0.4-task3-brief.md`, kolme Opus-agenttia (viestikapula 1), `line.bounds("lane")`, `fearless/lanemode`, `speed` caps, vown-kytkentä, testit `test_line_lane`, `test_lanemode`, `test_vown_lane` (+28); Lua 1033/1033, Python 23 OK.  **Jäi:** 10.4 pysäköidyt.

### 2026-11-24 (0.4.0 tehtävä 10.2, ajo v035-pito s23)
**Tehty:** briiffi `docs/briefs/v0.4-task2-brief.md` (+ lisäys), kolme Opus-agenttia (viestikapula 1), `fearless/guard` + vown-kytkentä, TRAFFIC_WAIT-korjaus, seuraamisväli lähemmäs, testit `test_guard`, `test_vown_traffic` (+22); Lua 1005/1005, Python 23 OK.  **Jäi:** 10.3 kaistatila.

### 2026-11-24 (0.4.0 tehtävä 10.1, ajo v035-pito s22)
**Tehty:** API-muistiinpanot, briiffi `docs/briefs/v0.4-task1-brief.md`, kaksi Opus-agenttia (viestikapula 1), havaintomoduulit + testit `test_lanes`, `test_traffic` (+18), pysäköintisäännön korjaus; Lua 983/983, Python 23 OK, ei ohjausvaikutusta.  **Jäi:** 10.2 jarrutussopimus.

### 2026-11-24 (0.3.7 tehtävä 9.5, ajo v035-pito s20)
**Tehty:** versio 0.3.7, README (valikko, rajoitteet, hyväksymistesti, muutoshistoria), Codex-katselmointi + uusinta, neljä korjausta, +5 testiä; Lua 965/965, Python 23 OK.  **Jäi:** PC-synkka (PC ei vastannut), pelitestit 0.3.3–0.3.7; seuraavaksi 0.4.0 liikenne.
### 2026-11-24 (0.3.7 tehtävä 9.4, ajo v035-pito s19)
**Tehty:** briiffi `docs/briefs/task-9.4-brief.md`, kaksi Opus-agenttia (viestikapula 1), valikko, ilmoitukset, loki, leima, tilarivi, M3:n lähtövaihde, e2e-testi `test_profile_e2e.lua` (+10 testiä); Lua 960/960, Python 23 OK.  **Jäi:** 9.5 viimeistely.

### 2026-11-24 (0.3.7 tehtävä 9.3, ajo v035-pito s18)
**Tehty:** API pelin lähteestä (`docs/api-notes.md`), suunnitelma `docs/briefs/task-9.3-design.md`, `room.lua` + `profiler.lua` + main-kytkentä + auton priors, valemaailman siirto/käsijarru, 22 uutta testiä (room 8, profiler 14); Lua 950/950, Python 23 OK.  **Jäi:** 9.4 integraatio.
### 2026-11-24 (0.3.6 tehtävä 8.6, ajo v035-pito s14)
**Tehty:** versio 0.3.6, README (muutoshistoria, rajoitteet, hyväksymistesti), Codex-katselmointi + uusinta, korjaukset 1–4 (+ hard-haara); Lua 871/871, Python 23 OK.  **Jäi:** PC-synkka (PC ei vastannut), pelitestit 0.3.3–0.3.6; seuraavaksi tehtävä 9 (0.3.7 profilointi, suunnitelma ensin).
### 2026-11-24 (0.3.6 tehtävä 8.5, ajo v035-pito s13)
**Tehty:** portaittainen pituuskoetin 40 m:iin, monikulmiojalanjälki, rajaton puoli, mutkan tolppa-vian juurisyy ja korjaus, ajotestit (l) 20 m kierto, (m) 50 m pysähdys, (n) tien poikki pysähdys, (o) levenevä este, (d2); Lua 865/865, Python 23 OK.  **Jäi:** 8.6 viimeistely.
### 2026-11-24 (0.3.6 tehtävä 8.4, ajo v035-pito s12)
**Tehty:** esteet ajolinjan rajoitteina (`fearless/cons`), validoitu ajopolku, päätös ajoajalla, uusinta 10 Hz, DECIDE_HOLD, viimeinen keino, monta rajoitetta, paluuvaihe, 0.3.3-manööverin poisto; Lua 849/849, Python 23 OK.  **Jäi:** 8.5 pitkät esteet.
### 2026-11-23 (0.3.6 tehtävä 8.3, ajo v035-pito s11)
**Tehty:** reunakoetin (`fearless/edge`, vobstacle), aloituskoetin 400 m, uudelleenrakennus jatkuvalla profiililla, sekakosketuksen marginaali, reunavahti → centre, rajanhaku full-linjan mutkissa, loki `edge`/`line_summary`; Lua 821/821, Python 23 OK.  **Jäi:** 8.4 esteet rajoitteina.
### 2026-11-23 (0.3.6 tehtävä 8.2, ajo v035-pito s10)
**Tehty:** seurannan korjaus (luistokorjattu pursuit + trackCorrection), lähtöankkuri, TRACK 0,2 m, ajonaikainen p95-kasvu; pyyhkäisty poikkeama 0,090 m; Lua 802/802, Python 23 OK.  **Jäi:** 8.3 reunan varmistus (+ rajanhaku full-linjan mutkissa).
### 2026-11-23 (0.3.6 tehtävä 8 suunnitelma, ajo v035-pito s8)
**Tehty:** `docs/v0.3.6-line-plan.md`, Codex-kritiikki (3 kriittistä, 5 vakavaa, 1 pieni → kaikki otettu §10), alatehtävät 8.1–8.6 briiffiin.  **Jäi:** toteutus alkaen 8.1 (käytävä ja linja).
### 2026-11-23 (0.3.5 tehtävä 7 viimeistely, ajo v035-pito s7)
**Tehty:** versio 0.3.5 (fa3e363), README muutoshistoria/rajoitteet/hyväksymistesti 0.3.5, Codex-katselmointi koko 0.3.5:lle → 3 vakavaa, korjattu (249340d), uusinta: kaikki korjattu, ei uusia. Lua 774/774, Python 23 OK.
**Jäi:** PC-synkka (`tools/sync_mod.sh` aikakatkaisu 60 s, PC ei vastannut) → asiakas ajaa ennen testiä. Seuraavaksi 0.3.6 ajolinja (ajon tehtävä 8).
### 2026-11-23 (0.3.5 tehtävä 6, ajo v035-pito s6)
**Tehty:** valeauton moottori ja vaihteisto (`FC.MANUAL6`), `fearless/gear`, `vgear`-integraatio, lähtövaihteen oppi, mutkan vaihtoesto 0,5. Lua 771/771, Python 23 OK. **Jäi:** tehtävä 7 viimeistely (versio, README, Codex-katselmointi koko 0.3.5:lle, synkka PC:lle). Pelin API -oletukset vaihteistosta todennetaan pelitestissä 7–8.
### 2026-11-23 (0.3.5 tehtävä 5, ajo v035-pito s5)
**Tehty:** G0/K profiiliin rajattuina lähtöarvoina (ecdf108), polkimien varjomalli R/B/P vaihteittain + luistonestojaksojen loki (4422e22). Lua 732/732, Python 23 OK. Briiffi `docs/briefs/v0.3.5-task5-brief.md`.
**Jäi:** tehtävä 6 vaihteet; PC-synkka vasta viimeistelyssä.

### 2026-11-23 (0.3.5 tehtävä 4, ajo v035-pito s4)
**Tehty:** rajanhaku sivupidolle (d1df26b), palautus (kaasu pois + kevyt jarru), sat-keskeytys ja puolittuva askel (0927272). Lua 709/709, Python 23 OK. Briiffit `docs/briefs/v0.3.5-task4-brief.md`, kapula `v0.3.5-task4c-baton1.md`.
**Jäi:** tehtävä 5 varjotila + G0/K; PC-synkka vasta viimeistelyssä.

### 2026-11-23 (aamuyö, 0.3.5 suunnitelma)
**Tehty:** ohjattu ajo `v034-huippu` tehtävä 8: `docs/v0.3.5-grip-plan.md` + Codex-kritiikki (`98bc4be`), asiakkaan vastaukset 1C 2A 3A 4A + "AI ottaa itse vaihteetkin hallintaan, ellei ole automaattiauto" → suunnitelmaan §3.9 vaihteet, tehtävä 6, testit ja hyväksymistestit 7–8 (`a7f6be9`). Uusi briiffi `~/.claude/state/ohjaa-v035-pito.md` (tehtävät 1–7 = 0.3.5, 8 = 0.3.6:n suunnitelma). Asiakkaan kysymykseen neuroverkosta / vahvistusoppimisesta vastattu chatissa (ei muuta 0.3.5:tä). Ajo `v034-huippu` VALMIS.
**Jäi:** PC-synkka (0.3.4 ei PC:llä), asiakkaan pelitestit 0.3.3/0.3.4; ajo `v035-pito` käynnistetään.
### 2026-11-23 (yö, 0.3.4 huippunopeus)
**Tehty:** ohjattu ajo `v034-huippu` tehtävät 1–7: 150 m/s katto + `plan.lim` + `win_dump` (`df0f467`), 2,6 km ikkunaketju (`8dcf1c8`), tutkan ulottuma 1,5 km + `T_rev` + budjetti + `scan_failed` (`b919364`), 90 m lookahead + K:n PNS-oppiminen (`53e32e3`), Frenet-käytäväsilotus + korkeus (`58adbbb`), Earthin koko reitti (`e0a4df4`), versio 0.3.4 (`75251cb`), README (`a4fbe33`, `70ceeb1`). Codex koko 0.3.4:lle: 1 kriittinen + 4 vakavaa + 1 pieni → 5 korjattu (`3eee2c3`, `5766ce0`, `4b9c06c`, `ff4ecdb`), uusinnat OK. Lua 608/608, Python 23 OK.  **Jäi:** synkka PC:lle (PC ei vastannut SSH:hon 23.11. ~01) → asiakas ajaa `tools/sync_mod.sh` ennen testiä; pelitesti (README → 0.3.4 + 0.3.3); 0.3.5 pidon oppiminen (suunnitelma + tuotekysymykset ensin).
### 2026-11-22 (myöhäisilta, 0.3.3 pito)
**Tehty:** asiakkaan 0.3.3-testi hiekalla (luxsedan, auton luistonesto pois): takapyörät sutivat 2–3× nopeutta → perä irti, crash/lost_control. Korjaukset: oma TCS (`5bc3c8a`), kevyiden osumien sieto (`bcb5b61`), vastaohjaus (`fc932ef`); Codex: 0 kriittistä, 3 vakavaa + 1 pieni → korjattu (`53ab722`, `77be73a`), uusinta OK. README `8530b2c`. Lua 549/549, Python 23 OK. Synkattu PC:lle.  **Jäi:** asiakkaan pelitesti (README → "0.3.3, pitokorjaukset"; tarkista `plan.beta_r` < 4° asfalttimutkissa), sitten 0.3.4 tehtävä 1.
### 2026-11-22 (ilta, 0.3.3)
**Tehty:** ohjattu ajo `v033-vaisto` valmis: oma AI kiertää lyhyen staattisen esteen (`evade`, koettimet, `evader`, integraatio `vown`iin), valikkoon *Obstacle evasion: on/off*, versio 0.3.3, README (muutoshistoria, rajoitteet, hyväksymistesti 0.3.3). Codex-katselmointi koko 0.3.3:lle + uusinta kriittisille: kaikki 4 löydöstä ja uusintakatselmoinnin uusi riski korjattu testeineen (6+1 uutta testiä, jokainen kaatui ennen korjausta). Lua 524/524, Python 23 OK. 0.3.3 synkattu PC:lle.  **Jäi:** asiakkaan pelitesti (README → Hyväksymistesti 0.3.3; myös 0.3.1/0.3.2-kohdat koskevat), ajolinjan ja huippunopeuden järjestys asiakkaalta.
### 2026-11-22 (ilta, 0.3.2)
**Tehty:** synkka 0.3.1 PC:lle. Asiakkaan Earth-testi kesken: oma AI jäi motarilla 160 km/h:iin (esteentunnistuksen katto) ja pysähtyi tien keskellä olevan liikennemerkin eteen. 0.3.2: hätäjarrutus esteelle (0,8·0,95·μ·g, ei menun kattoa), tutkan ulottumaan +1 s vahvistusmatka, katto asfaltilla 160 → 213 km/h. Codex: 1 vakava (asfaltti → sora esteen edessä, kirjattu rajoitteeksi), 1 pieni (kiihdytystesti mittasi vain ruutua, korjattu ja mutaatiolla todennettu). Lua 437/437.  **Jäi:** 0.3.2:n synkka asiakkaan testin jälkeen, lokit (`scan`-tilasto 1 km:n tutkan arvioon), väistön ja huippunopeuden järjestys asiakkaalta.
### 2026-11-22 (iltapäivä, t7)
**Tehty:** v0.3.1 t7 viimeistely: versio 0.3.1, README (oma AI, valikko, rajoitteet, hyväksymistesti 0.3.1). Codex-katselmointi koko osalle: 1 kriittinen (vieras `stop`-tila jätti kaasun päälle), 3 vakavaa (pysäytysvirhe, esteiden kantama vs. nopeus, ylikulkusillat) korjattu testeineen; 1 pieni (alle 2 m:n katos) rajoitteeksi. Uusintakatselmointi kriittiselle: 2 pientä reunatapausta korjattu. Lua 434/434.  **Jäi:** asiakkaan pelitesti (README → Hyväksymistesti 0.3.1), sitten osa 3 (profilointi).

### 2026-11-22 (yö, t5)
**Tehty:** v0.3.1 t5: esteentunnistus `fearless_vobstacle` molemmille kuljettajille. Oma AI pysähtyy 5 m ennen estettä ja pysäköi (`obstacle`), pelin AI saa ikkunan ja siirtyy pysähdykseen (`obstacle`). Lisätty ilmoitukset, lokitapahtumat `obstacle` ja `scan` sekä GE-testien yhteinen alusta `tests/lua/ge_drive.lua`. Estetestejä 13 (`test_ge_obstacle`), Lua 412/412.  **Jäi:** t6 valikko (myös esteentunnistuksen kytkin, `opts.obstacles`), t7 viimeistely ja Codex.

### 2026-11-22 (yö)
**Tehty:** Earth-lokista juurisyy: pelin AI jäätyy tieverkon uudelleenrakennuksessa (ei esteiden takia). 0.3.0-korjaus `8ffa0e8`: reitti uudelleen `onVehicleMapmgrUpdate`sta, jumi-, peruutus- ja törmäysvahti, Codex 2 vakavaa korjattu, testit 220/220, synkattu PC:lle. Esteentunnistus suunnitelmaan (§5.6, asiakkaan päätös).  **Jäi:** asiakkaan Earth-testi korjauksesta; osa 2 ohjattuna ajona `v03-oma-ai`.

### 2026-11-22 (myöhäisilta)
**Tehty:** v0.3 osa 1 (0.3.0): nimi Fearless Driver myös sisäisissä tunnisteissa, selvitysmodi poistettu (Lua-testit 270 → 205), loki kevennetty ~200 → ~44 MB/h (testin mittaus). Codex: 4 pientä löydöstä korjattu. Synkattu PC:lle.  **Jäi:** vanhan `rajalla`-kansion poisto PC:ltä (lupa), asiakkaan pelitesti, sitten osa 2.

### 2026-11-22 (ilta)
**Tehty:** v0.3:n suunnitelma `docs/v0.3-plan.md`: asiakkaan tuotevalinnat, pelin rajapinnat lähteestä ja Codex-kritiikki (1 kriittinen ja 9 vakavaa, kaikki mukana).  **Jäi:** asiakkaan hyväksyntä ja osan 1 toteutus (nimenvaihto, selvitysmodin poisto, lokin kevennys).

### 2026-11-22 (iltapäivä)
**Tehty:** v0.2:n hyväksymistesti pelissä: kohdat 1–10 OK. Löydetty ja korjattu käsijarruvika (0.2.1, Codex 3 kierrosta) sekä Steam Inputin aiheuttama ohjainongelma (asetus). Uusintatesti 0.2.1 OK: 6/6 käynnistystä, luovutukset toimivat. Nimeksi tulee Fearless Driver.  **Jäi:** v0.3:n suunnitelma (profilointi + oma ohjain).

### 2026-11-22
**Tehty:** v0.2 (0.2.0) toteutettiin ohjattuna ajona kuudessa tehtävässä: vale-peli pelin lähteen mukaan, auton puoli (`rajalla_vdrive`, `rajalla_vinput`), GE ja loki (`rajalla_main`, `rajalla_log`, toiminnot), aivolinkki (`rajalla_link` ja aivojen tilarivi), Codex-ristiinkatselmointi korjauksineen, sekä README:n ajo-ohje ja hyväksymistesti. Testit: Lua 261/261, Python 23 OK. DoD-validointi meni läpi.  **Jäi:** synkka PC:lle ja pelitesti (asiakas sammutti PC:n, jatketaan 23.11.), Earth-ajo.

### 2026-11-22 (yö)
**Tehty:** v0.2:n suunnitelma `docs/v0.2-plan.md`. Pelin AI- ja toimintorajapinnat selvitettiin lähteestä, ja Codex kritisoi suunnitelman kahdesti (kaikki kriittiset ja vakavat korjattu). Asiakkaan ajoasetukset kirjattu.  **Jäi:** toteutus ja Earth-ajo.

### 2026-11-21 (yö)
**Tehty:** Ohjaustesti pelissä onnistui (`control=ok`, `cleanup=ok`): `DIRECT` seuraa 1 ruudussa, padisuodatin pehmentää ohjausta ~0,28 s, vapautus puhdas. Tulokset `docs/findings.md`:hen (kysymys 7). Korjattu diagnostiikkavirhe: uusi ajo perii edellisen ajon GE-ruutunumeron.  **Jäi:** Earth-ajo ja v0.2:n suunnitelma.

### 2026-11-21 (myöhäisilta)
**Tehty:** Ajot 2–3 onnistuivat pelissä (verkko, anturit, GPS, syötteiden tunnistus). Ohjaustestin turvakatko korjattu Codex-löydösten pohjalta (kolme kierrosta, ei vakavia jäljellä). SSH-avain käytössä, pelin Lua-lähde Macilla.  **Jäi:** `controlTest()`-ajo, Earth-ajo ja v0.2:n suunnitelma.

### 2026-11-21 (ilta)
**Tehty:** 1. selvitysajo pelissä. GE-puoli, socket ja GPS-reitti toimivat. Ajoneuvopuolen `init`-nimitörmäys korjattu (`8d469ee`), konsolirivi näyttää verkon ja ajoneuvon tilan, ja synkkaskriptit pakottavat IPv4:n.  **Jäi:** SSH-avain, 2. ajo ja findingsien analyysi.

### 2026-11-21
**Tehty:** Repo ja git. Protokolla v0 (`docs/protocol.md`). Python-aivot (`brain/`), testiasiakas (`tools/fake_game.py`), synkkaskriptit ja 16 testiä. Rajapintaselvitys julkisista lähteistä (`docs/api-notes.md`). Selvitysmodi 0.1.0 (`mod/rajalla/`, ~3 200 riviä Luaa) ja simuloitu LuaJIT-testisarja (63 testiä). Codex-katselmointi: 13 + 4 löydöstä korjattu (siivouskuittaus, ajotunnisteet, reaaliaikainen aikataulu, ohjaustestin vapautuksen tarkistus).
**Jäi:** Selvitysajo oikeassa pelissä (vakiokartta + Earth) ja tulosten analyysi. Pelin Lua-lähdekoodin haku Macille.
