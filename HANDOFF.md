# Handoff
Päivitetty: 2026-12-08 · Claude · main = q124 + q128 yhdistetty · PC = a7aeec2 (7.12. klo 22:05)
GitHub: JS-Fi/FearlessDriver (JULKINEN, GPL-3.0). origin/main = 0.4.21-snapshot (8.12., asiakkaan pyynnöstä). Push ja PC-synkka vain pyynnöstä.

## Työn alla
q109 neuroverkon laajennus (docs/briefs/q109_nn.md) + q107 Sharp turn (docs/briefs/q107b_turn_room.md). Asiakkaan lupa 7.12. usealle
Sonnet- ja Codex-agentille. PC:llä a7aeec2. Uusi synkka vain luvalla.

## Tarkka jatkokohta
1. SYNKATTU 7.12. klo 16:40 asiakkaan luvalla (9858991): q109 C (flex), q112 (kaistat), q110 (tiellä pysyminen), q111 (ABS:tön jarrutus) ja
   katselmoinnin korjaukset. Pelissä kokeilematta. Seuraava synkka vain uudella luvalla (sync21.sh scratchpadissa, tools/sync_mod.sh varalla).
2. Pelissä katsottavaa: `path`-rivien route_fix / fix_w (> 0 asfaltilla) / route_ms, route_hold; lanes_n moottoritiellä; pass mode "lanes";
   stop_cap noabs_up; turn crawl (2/2 done 7.12.); flex dec-riveillä.
3. TILA 8.12.: MAINISSA, PC:llä EI (koko sarja 2600/0, Codex katselmoi 2 kierrosta): q122:n Codex-korjaukset, q125 D peruutus, q126 turhat jarrutukset,
   q124 piennarohitus, q128 liittymien kapeat reunat (WIN.bridgeNarrow). CHANGELOG 0.4.21 päivitetty.
   Asiakas 8.12.: PC-testi myöhemmin, EI synkkaa vielä → kun asiakas sanoo "Synkkaa" ja peli on kiinni: scratchpad/sync21.sh (vie mainin HEADin), tarkista erot, Ctrl+L ja Ctrl+R.
   (e) Pelissä katsottava: pass-rivit side "near" (start uOut / vNeed / gapStart, done sideGap, skip near_*, near_brake), veh_guard-jarrut niiden aikana, ruutuaika (pitkä
       luotaus vain > 26 m/s, edge REACH_FAR_T 10 s); bad-merkit; lim=vehicle-jarrutukset kaukaa; phase "stretch" gap-ohituksissa; liittymät moottoritiellä.
       Tunnettu: ohitettava, joka ajautuu >= 1 m/s vasta ~35 m ennen rinnalle tuloa, osuu (hyväksytty). vownissa st.rhd == true = VASEMMANPUOLEINEN liikenne.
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

## Laatuportit
Koko Lua 2409/0 ennen q97:n viimeistä korjausta; q99 ja q104 jälkeen laajat osasarjat 507/0 · Python OK.

## Tiedä tämä nyt
- PC-synkka puhtaasta viennistä (`git archive HEAD mod/fearless_driver` → rsync --checksum), jos työpuussa on agentin töitä.
- 16:35 risteys (asiakas): hiljaa ja myöhään; pitäisi kääntää aiemmin sisäkautta (jono 88). 16:30-merkki: Earthin huono tie.
- Vasemmanpuoleinen liikenne Englannissa: oma kaista d ≈ −1.65, passing side +d (pass.lua `rhd`).
- GitHub-julkaisu = snapshot (`git commit-tree "main^{tree}" -p origin/main`), vain pyynnöstä; tarkista polut ennen.
- Koko Lua-sarja `tools/run_lua_tests.sh -j 6` (~10 min, aja taustalla); älä muokkaa Luaa sarjan aikana.
  vown.lua/main.lua 200-local-raja → VEH.*/M.*. Python: `python3 -m unittest discover -s tests` (ei pytestiä).
- Ei `pkill -f`, ei paljasta luajitia. Worktreet: poisto vain luvalla. `_common.sh` vaatii bashin.
