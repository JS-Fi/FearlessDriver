## 1. Lähtötilanne

**Suositus on itsesäätyvä hybridi.** Nykyinen ajuri laskee, mitä autolla voi tehdä tässä
tilanteessa. Opittu osa valitsee sallituista vaihtoehdoista ja säätää niiden tavoitenopeuksia.
Ensimmäinen työ on tehdä turha odottaminen mitattavaksi, korjata 0.4.12:n tilavirheet ja
tallentaa ohituspäätökset kokonaisina. Pieni neuroverkko kannattaa rakentaa vasta, jos se
parantaa yksinkertaisemman mallin tuloksia uusilla autoilla ja teillä.

### Mitä dataa on käytössä

Alla on kahden tuoreen Earth-lokin poiminta. Oma ajo tarkoittaa AI:n simulaatioaikaa,
varjo tarkoittaa varjotyökalun yhteenlaskettua havaintoaikaa. Pelin lokitiedosto voi sisältää
useita AI-ajoja ja varjojaksoja. Taulukon lähde ovat samalle tiedostolle ajetut projektin
`score`-, `meets`-, `overtakes`-, `bends`- ja `tune`-raportit.

| Earth-loki | Oma ajo | Kohtaamiset AI / käsin | AI-ohitukset | Varjo-ohitukset | Mutkat |
|---|---|---|---|---|---|
| `20261204_235607`, 0.4.12, SleeperSahko, jatkuu 5.12. | 7 ajoa, 18,1 km, noin 16 min | 18 / 31. AI:lla 9 pysähdykseksi luokiteltua kohtaamista ja 14 päättynyttä puhtaasti. Käsin 3 pysähdystä. Raportti ei havainnut kosketuksia kummallakaan. | 31 aloitettiin. 12 `done`, 8 `abort`, 11 `back`. Ensimmäinen 5,79 km:n ajo tuotti 9 kohtaamista, 8 ohitusaloitusta ja 2 mutkanäytettä. | 344 s, 10 varjojaksoa, 564 `w_pass`-riviä. 20 tunnistettua käsiohitusta, 13 puhdasta, joista sääntö olisi yrittänyt 7 (54 %). | 5 `bend`-näytettä, 1 luistomerkintä |
| `20261204_195933`, 0.4.10, OmaTehoLux | 1 ajo, 5,20 km, 208 s | 1 / 41 | 13 aloitettiin. 4 `done`, 6 `abort`, 3 `back`. | 344 s, 572 `w_pass`-riviä. 22 käsiohitusta, 17 puhdasta, joista sääntö olisi yrittänyt 8 (47 %). | 1 `bend`-näyte |

Luvut kuvaavat näitä ajoja. Raportin 9 AI-pysähdystä sisältää myös tilanteita, joissa
päätös luokittui pysähdykseksi mutta mitattu `v_min` jäi nollan yläpuolelle. Uusimmassa
varjossa yksi kolari voi osua useamman ohituksen aikaikkunaan. Handoffissa on kaksi
kolaria, kun taas `overtakes` merkitsi neljä ohitusepisodia vaurioituneiksi.
Varjon kohtaamisten mediaani 2,81 m on **keskipisteväli**. Noin 0,8 m kylkiväli on
arvio oletetuilla leveyksillä, kun taas AI:n 0,99 m mediaani puhtaissa kohtaamisissa
on reunaväli. Käsin ajettu `v_min`-mediaani 52,9 m/s ja AI:n 16,0 m/s ovat
kuvailevia lukuja eri tilannejakaumista. Niistä ei voi laskea mallin suoraa
nopeustavoitetta. Uusimman varjon kuudesta puhtaasta ohituksesta, jotka sääntö
olisi jättänyt yrittämättä, kolme kaatui näkyvyyteen (luodattu 176–205 m, arvioitu
tarve 237–307 m) ja kolme vastaantulijaan (ennustettu aikavara noin −1,2…−3,4 s).
Nämä kuusi ovat ensimmäiset käsin tarkistettavat tapaukset.
[Pelitesti ja varjo](../HANDOFF.md) · [Kohtaamisraportin mittaus](../brain/acceptance/meets.py#L193) · [Varjon episodit ja kolarin liitos](../brain/acceptance/overtakes.py#L230)

### Päätöshetki ja lopputulos lokissa

| Päätöspolku | Mitä voi käyttää nyt | Mitä opetusnäytteestä puuttuu |
|---|---|---|
| **Seuraaminen ja ohitus** | `lead` kirjaa tilan, välin ja liidinopeuden. `pass` kirjaa `prep/skip/start/lock/abort/back/done` eri kentillä. `start` sisältää aikaa, näkyvyyttä ja paluumarginaaleja, `skip` syyn ja kyseisen haaran diagnostiikkaa. `opp enter/leave` kirjaa mitatun paluun ja mahdollisen `onc_t`:n. | Sama päätösvektori kaikille ehdokkaille, myös odota, hylätty reitti ja arvioimatta jäänyt ehdokas. Estot ja vaihtoehdot samalta hetkeltä, auton ja havainnon tila sekä manööveritunnus. `done.gap` koskee ohitettua autoa ja `done late inLane=false` voi edeltää todellista paluuta. Hylätyn ohituksen lopputulos on tuntematon. |
| **Kohtaaminen ja kapea tie** | `meet_sample` yhdistää osan lähtöarvoista (`hw`, nopeudet, mitat, `d0`) mitattuihin lopputuloksiin (`v_min`, väli, odotus, vaurio, `outcome`) ja kirjaa sitovan rajan ja säätöarvoja. `narrow_stop` ja `veh_guard` auttavat syyn jäljityksessä. | Erillinen tapahtuma ennen päätöstä: käytävä, vaihtoehdot, tuoreus, kattavuus ja jokainen sitova/vetoava raja. `decision` on osin jälkiluokitus ja `bind` voi vaihtua episodin aikana. Nykyinen `contact_dmg` voi jäädä pois vauriottomassa näytteessä. Erota mitattu nollavaurio, puuttuva mittaus ja geometrinen kosketusepäily. |
| **Jono, nokikkain, väistö ja käännös** | `stand_sample` kirjaa jonon, odotuksen, tuloksen ja seurannan katkeamisen (`cens`). `evade`, `line`, `cross`, `veh_guard`, `obstacle_sample` ja koodin käännösnäyte kertovat vaiheita, estoja ja toteumia. Tuoreimmassa lokissa 3 jononäytettä, 6 estenäytettä, 0 `turn_sample`. | Yhteinen päätös–toteuma-pari ja kohteen sukupolvi. Jonon liikkeellelähtö ja katkeaminen omiksi tiloikseen. Linjalle lähtö, paluu, toteutunut eteneminen ja esteen väistymisen syy erikseen. |
| **Mutka ja pito** | L4a:n lokitapahtuma on `bend`. Sisääntulossa jäädytetään fysiikan `v_pred`; lokissa on myös toteutunut geometria, vauhti, sivukiihtyvyys, luisto ja pinta. `learn_obs` antaa mm. rajahaku-, ABS- ja pitohavaintoja. | Aloita näyte geometriasta ennen jarrutuspäätöstä. Nykyinen `bend` edellyttää sitovaa `curve`-rajaa ja vähintään 5 m:n kaarta; liikenteen rajoittamia mutkia jää pois, eikä varjolla ole vastaavaa mutkaparia. `pw` voidaan laskea lopussa toteutuneella `v_min`:llä ja `peak_at` kuvaa toteumaa. Niitä ei saa lukea sisääntulon piirteiksi. |
| **Asiakkaan varjoajo** | `w_pass` noin 0,5 s välein liidin ollessa näkyvissä ja tuomion vaihtuessa. Samasta ajasta on telemetriaa ja n. sekunnin välein `w_tr_car`. Useissa näytteissä on `sight/need/needSpawn`, `hardMin`, pitoarvio, liidi, vastaantulijat ja varjon tuomio. | Auton korin tarkat ylitys- ja paluuhetket, mitat molemmista autoista, päätöshetken varma tilanne ja yhdenmukainen GPS-/tieikkuna. Raportti parittaa viimeiseen tuomioon vähintään sekuntia ennen arvioitua ylitystä ja käyttää tarvittaessa myöhäisempää näytettä. Varjotuomio ei toista koko AI:n linjanrakennus- ja paluusilmukkaa. |

Lähteet päätöskohdille: [oma ajosilmukka ja päätösten järjestys](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L12708) · [ohituslokitus](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L11000) · [kohtaamisnäyte](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L8688) · [mutkan avaus ja sulku](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L3213) · [varjon mittaukset](../mod/fearless_driver/lua/vehicle/extensions/fearless/vwatch.lua#L29).

L1:n kiihtyvyyskäyrä **tallentuu jo** profiiliin, myös lokerohistoriaa rajatun
tallennusbudjetin puitteissa. Pito, ohjauksen kalibrointi, vaihdeoppi ja `stopCap`
tuottavat käyttökelpoisia kykyarvioita. L2c:n a–c ovat osin ajossa: GE omistaa
säätötilan, `stand_wait_s` ja `standoff_s` otetaan ajoon lähtöhetkellä,
`meet_free_gap` on varjossa. Tuoreimman lokin 10 `tune start` -riviä eivät
tarkoita 10 ajettua ajoa. Muutoksia oli nolla, eikä yhdenkään kohtaamisen
`bind` ollut `meet_cap`. [L1:n toteutushistoria](../PROGRESS.md#loki) · [Tehoprofiilin tallennus](../mod/fearless_driver/lua/common/fearless/power.lua#L328) · [Nykyinen säätönäytteiden valinta](../mod/fearless_driver/lua/common/fearless/tune.lua#L271)

## 2. Tavoitearkkitehtuuri

| Vaihtoehto | Hyöty tässä projektissa | Rajoite ja tarvittava data |
|---|---|---|
| **A. Opitut osat sääntöajurissa** | Ohitusmalli arvioi käynnistettävän ehdokkaan lopputuloksen ja odottamisen hinnan. Kohtaamismalli ehdottaa nopeutta käyränä mitatun vapaan kylkitilan ja sulkeutumisnopeuden mukaan. Mutkamalli korjaa fysiikan nopeusennustetta pienellä kertoimella tai arvioi aikaa maksavan luiston riskin. Auton fysiikka-arvio päivittyy ajossa ja autokohtainen mallikorjaus alkaa nollasta. | Tarvitsee satoja itsenäisiä, eri lopputuloksia sisältäviä episodeja per tehtävä ja mahdollisuuden testata vaihtoehtoja pelissä. Aloita kynnysten ja fysikaalisen laskun vertailutasosta. Seuraava askel on logistinen regressio ohituksille ja rajattu regressio tai monotoninen väli–nopeuskäyrä kohtaamisille. Pieni MLP vain mitatusta tarpeesta. |
| **B. Käyttäytymiskloonaus / DAgger** | Asiakkaan tapa valita ohitushetki, väli, nopeus ja linja toimii tyylin opettajana. Käyttäytymiskloonaus voi ehdottaa *odota / yritä* tai tavoitenopeutta. DAggerissa AI tuo esiin omassa ajossaan kohtaamansa erimielisyydet ja asiakas merkitsee tai ajaa valitun tilanteen uudelleen. | Toteutunut ohitus yhden kuljettajan tilasta ei opeta AI:n toipumista. Kerää myös tarkoituksella jätetyt aukot, siirtymät omaan kaistaan, jonot ja korjausliikkeet. DAgger tarvitsee AI:n päätöshetken piirteet ja asiakkaan valinnan niille, esimerkiksi pysäytetystä tilannekuvasta. Muutama täsmämerkitty kierros on hyödyllisempi aloitus kuin poljinten kopiointi. |
| **C. Vahvistusoppiminen tai toistuvat kokeet** | Pelissä samaa asetelmaa varioimalla selviää, mitä muutos aiheuttaa ohituksen kestolle, paluulle ja viiveelle. Aloita rajattujen parametrien vertailulla ja käyttökustannuksella. Jos toistosilmukka toimii, kokeile myöhemmin vahvistusoppimista manööverivalinnalle tai pienelle fysiikkakorjaukselle. | Tarvitsee tuhansia käyttökelpoisia jaksoja, nopeat alkuasetelmat, aikarajat ja todennettavan episodeista toiseen palautuksen. Samassa liikenteessä toimivat käsikirjoitetut tai aiemmin tallennetut vastapuolet riittävät aluksi. Itsepeli vaatisi myös muiden autojen hallinnan ja niiden palkkiot, ja voi opettaa käyttäytymistä, jota pelin tavallisella liikenteellä ei esiinny. |
| **D. Päästä päähän -ohjaus** | Voisi kokeessa oppia ajolinjan ja polkimet yhdessä. | Vaatisi vähintään kymmeniä tunteja yhtenäistä tila–ohjausdataa eri autoilla sekä tuhansia suljetun silmukan kokeita harvinaisille virheille. Jokainen ruutu, vaihtoehtoinen tie ja renkaan käytös pitäisi kattaa. Nykyinen varjo kattaa ohitustuomion ja katkonaisen ympäristön; ruututaajuudella pyörivä verkko joutuisi silti toimimaan vahdin ja olemassa olevan fysiikkarajan alla. Tutkimuskokeeksi vasta erillisen tavoitteen perusteella. |

**Ensimmäinen tuotantopolku:** L1:n mittarit → L2/L2b:n merkityt päätökset ja korjattu
vertailutaso → L2c:n rajattu säätö → L6:n ohitusennustin. Kohtaamisten osalta aloita
nykyisellä `meet_free_gap`-varjolla ja erota turha pysähdys, sitova nopeuskatto ja
todellinen ahdas kohtaaminen. Tee L3:n havainnoinnin luotettavuustyötä rinnalla.
L4a:n mutkadataa kerätään heti, L4b ja L7 seuraavat sen kattavuutta. Puhdas kaarre
todistaa, että ajettu nopeus onnistui. Suurin ajettavissa oleva nopeus jää auki
ilman rajahakua tai vertailua suuremmalla nopeudella. Erota hallittu luisu,
aikaa maksava luisto ja muu nopeutta sitova syy. L5 on oma rataominaisuus
ja L8 kokeilualusta. [L1–L8 ja asiakkaan päätökset](learning-plan.md#3-vaiheet)

### Miten rohkeus maksetaan

Käytä simulaatiosekunteja. Paritetun pelitestin perustulos on aika saman reittiosuuden
maaliin. Merkitse keskeytynyt ja maaliin pääsemätön ajo, ja raportoi maaliinpääsy samalla
testihorisontilla. Kiinteä aikaraja tai törmäyksen aiheuttama lyhyt ajo ei saa parantaa
tulosta. Paikallinen ohituspäätös vertailee sallitun yrityksen odotettua aikahyötyä
odottamiseen ja laskee mukaan lopputulosriskin. Asiakkaan hyväksymä
`P(puhdas) > X` toimii ensimmäisen mallin rohkeussäätimenä. Raportoi samalla odotettu
hyöty ja eri lopputulokset, koska kaksi yhtä todennäköisesti puhdasta yritystä voi
erota kolaririskin ja säästetyn ajan suhteen.

| Tapahtuma | Kustannus ja mittausehto |
|---|---|
| Kolari | **30 s** per todellinen episodi. Yhdistä sama vauriotapahtuma yhden episodin alle. Reset ja katkennut ajo omiksi koodeikseen. |
| Keskeytetty ohitus | **3 s** per `abort`. Raportoi `back` erikseen; sovella 3 s myös paluuseen, kun aloitettu yritys todella päättyi keskeytykseen. Valmistelun hylkäys ja jatkunut odotus saavat oman merkinnän. |
| Läheltä piti | **5 s**, kun todellinen vastaantulijan aikaväli paluussa on alle 1,0 s. Erota ennustettu `slack`, mitattu aikaväli ja epävarma paluu. Selvennä pistemääritykseen kumuloituuko samaan kolariin osunut läheltä piti. |
| Aika hitaamman takana | **2 s ilmaista, sen jälkeen 0,5 s/s** yhtäjaksoista liidin rajoittamaa episodia kohden. Käytä vapaata tavoitenopeutta ja sitovaa rajaa. Lyhyt havaintokatko tai samaan jonoon vaihtuva liidi ei saa avata uutta armonaikaa. |
| Pidon menetys | **0 s lisäkustannusta**. Ajanmenetys näkyy ajassa ja mahdollinen osuma vauriossa. Hallittu luisu voi olla nopea. |
| Muut signaalit | L1:n jumille suunnitelmassa 1 s/s. Erota aito odotus ja väärä pysähdys sekä pidä päällekkäiset viiveet näkyvissä. Vastakaista-aika ja muiden kova jarrutus tuottavat 0 s, vastakaista-aika jää diagnostiikkaan. |

`score.py` laskee jo raakalukuja, mukaan lukien `behind_s` ja `near_n`. Uusi 2 s:n
episodikohtainen armonaika ja painotettu kustannus on vielä toteutettava. Arvioi esimerkiksi
25,8 s:n takanaolo ensin episodeina, sillä koko ajon summasta ei voi vähentää yhtä
2 s:n armonaikaa. [Päätökset 4.–5.12.](../PROGRESS.md#päätökset) · [Raakalaskenta](../brain/acceptance/score.py#L231)

**Vahdin ja mallin työnjako:** rakenna ehdokkaat kuten nykyisin, lukitse kullekin
sallittu alue ja anna mallille vain sen sisäinen valinta. Nykyinen varaus, reuna- ja
paluutarkistus voi hylätä ehdotuksen myös myöhemmässä vaiheessa, kun liikenne muuttuu.
Kirjaa ehdotettu, rajattu ja toteutettu toiminto syineen. Live-ajossa käytä
viimeisintä hyväksyttyä sääntöpolkua, jos malli puuttuu, tiedot vanhenevat tai ovat
tuntemattomia. Sääntöpolku sisältää nykyisen häiriötoiminnan. Keskeneräinen manööveri
jatkuu nykyisen keskeytys- ja paluukoneen ehdoilla. Vahdin vetoa ei saa opettaa mallin
onnistumiseksi. [Ohituksen validointi](../mod/fearless_driver/lua/common/fearless/pass.lua#L1062) · [Ajoneuvovahti](../mod/fearless_driver/lua/common/fearless/guard.lua#L526)

### Onko reset-and-retry käytännössä mahdollinen?

**Vakiokartalla uskottava, Earthissa testattava.** GE:n nykyinen profiloija kutsuu
`spawn.safeTeleport`-funktiota asetuksella `resetVehicle=true` ja odottaa,
että korjattu auto asettuu lähtöpaikkaan. Tämän päälle voi rakentaa
vakiokartalle yhden liidin ja yhden vastaantulijan käsikirjoitetun kokeen. Pelin
lähdekopiossa `be:setSimulationTimeScale` ja `be:setPhysicsSpeedFactor` esiintyvät
käytössä. PC:n saavutettava nopeutus ja episodeista toiseen säilyvä toistettavuus
ovat vielä mittaamatta. BeamNG.techin dokumentaatio kuvaa kiinteän askelluksen ja
nopeuskertoimen. Se on eri ympäristö kuin tässä käytössä oleva BeamNG.drive.
[Projektin reset-selvitys](api-notes.md#korjaus--siirto-valinta-spawnsafeteleport-resetvehicle--true) · [Profiloijan siirtopolku](../mod/fearless_driver/lua/ge/extensions/fearless/profiler.lua#L127) · [BeamNG.tech Deterministic Mode](https://documentation.beamng.com/beamng_tech/deterministic_mode/)

Tee PC:llä 30 toistoa samasta lähtötilasta liikenne pois ja toiset 30 käsikirjoitetuilla
autoilla. Kiinnitä kartta, kokoonpanot, pinta ja sää, lähtöpaikka, suunnat, liike,
liikenteen aloitusajat ja profiilien lähtötilat. Mittaa seinäkelloaika mukaan lukien
reset, onnistuneet jaksot/tunti, päätösten yhtäpitävyys ja hajonta kohtaamishetkessä,
paluuajassa ja kylkivälissä. Testaa perusnopeus ensin, suurempi kerroin erillisenä ajona.
Toista lopuksi lämpimästä välimuistista yhdellä lyhyellä Earth-osuudella: tarkista
ankkuri, kuorman valmistuminen, GPS, ajoneuvosukupolvet, vauriot, vaihde, kaikki
syötteet ja tuoreet havainnot ennen jakson aloitusta. Earthin karttateleportti siirtää
maailmaa; se ei yksin palauta liikenteen tai ajurin tilaa. Jos hajonta dominoi
A/B-eroa tai siirto vie kohtuuttomasti aikaa, käytä Earthia hajautettuun
hyväksymistestiin ja vakiokarttaa koulutuskokeisiin. Esimerkiksi 20 simulaatiosekunnin
jakso ja 10 s reset tuottavat 1× nopeudella teoriassa 120 yritystä tunnissa.
Todellinen määrä ja käyttökelpoisten jaksojen osuus ratkaisevat L8:n.

**Asiakkaan idea 2026-12-05: sama Earth-reitti uudelleen.** Aseta GPS-määränpää, aja (AI tai käsin) ja palauta auto
lähtöpaikkaan ennen maalia (pelin kotipaikan tallennus/palautus tai Earthin paikat), jolloin Earthin reitti säilyy ja
sama tie ajetaan uudelleen. Hyödyt: vertailukelpoiset kierrokset samalla tiellä (L5 A→B-aika, A/B ennen ja jälkeen
korjauksen, samat mutkat toistuvasti). Huomiot: liikenne vaihtelee joka kierroksella (hyvä vaihtelulle, A/B:ssä
liikenne pois tai riittävästi toistoja); oma ajo päättyy palautukseen, joten AI käynnistetään kierroksittain; saman
reitin kierrokset pidetään samassa jakoryhmässä (kohta 5). Tarvitaan reittitunniste lokiin (lähtöpiste + määränpää)
ja kierrosvertailu raporttiin.
[Earthin lähde ja striimaus](https://github.com/TecnaGamer/BeamNG.Earth) · [Earthin ankkuri- ja GPS-rajapinta](https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/ADDONS.md)

## 3. Autojen oppiminen

Opeta yhteinen päätösmalli sekunneilla, metreillä ja mitatuilla kyvyillä.
Ohituksessa vertaa arvioituja ulos–ohi–takaisin-aikoja käytettävissä olevaan aikaan,
paluuaukon etu- ja takavälejä vaadittuihin väleihin ja näkyvää matkaa
jarrutus-/paluutarpeeseen. Lisää nopeusero, liidin kiihtyvyys, kaltevuus, ajoneuvojen
mitat, jäljellä oleva veto ja jarrutus yhdistetyn pidon ellipsillä sekä mittausten
luottamus. Kohtaamisessa hyödyllinen piirre on korin pyyhkäisystä jäävä tila
seurantavirheen jälkeen ja sulkeutumisnopeus. Mutkassa käytä geometrian asettaman
sivukiihtyvyyspyynnön suhdetta pinnan mitattuun sivupitoon ja sisääntulon
jarrutusvaraan. Profiiliavain tarvitaan ryhmittelyyn, käyttöönottoon ja rajattuun
autokohtaiseen korjaukseen. Jätä nimi pois yhteisen mallin syötteistä.
[Autoneutraalit piirteet](learning-plan.md#5-autokohtaisuus) · [Tehon käyttö ohituslaskennassa](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L10713)

| Milloin | Vaadittu tieto ja käyttö |
|---|---|
| **Ennen ensimmäistä automaattista ajoa** | Lue korin leveys, ulottumat ja akseliväli, vaihde- ja jarrujärjestelmän tila, pinnan ja pyöräkosketuksen lähtötieto, ehjä ohjaus sekä validi profiili tai rajatut oletukset. Nykyinen lähtökalibrointi ja sääntöajo riittävät tuttuun perusajoon. Jos geometria tai ohjaus puuttuu, luovuta nykyisellä virhepolulla. Uuden pinnan kohdalla voimassa on sen oma lähtöraja. |
| **Ennen opitun lisärohkeuden käyttöä** | Mittaa asianomaisella pinnalla ohjausvaste, jarrutuksen toteuma (myös ABS:ton/heikentynyt), vakaan kaarteen pito ja vakaat täyskaasun näytteet manööverin nopeusalueelta. `power.lua` käyttää 5 m/s:n lokeroita, vähintään 3 hyväksyttyä 0,3 s:n näytettä per lokero ja viimeisistä enintään 24 näytteestä p80-arviota. Seuraavaan ohitukseen tarvitaan käyttökelpoinen kattavuus sen kiihdytysalueella, ei tiettyä ajominuuttien määrää. Tyhjä lokero, vaihtaminen, sutiminen tai epävarma alusta merkitään. |
| **Ensimmäisillä minuuteilla ja myöhemmin** | Haluttaessa nopeuta mittausta nykyisellä 5–8 min:n `Profile car` -ajolla (ohjaus, suora kiihdytys/jarrutus, pitoympyrät liikenteettömällä alueella). Varmista profiilin riittävyys ja tarvittavat teholokerot erikseen. Ajo ja hyväksytyt käsiajon täyskaasujaksot täydentävät profiilia. Suuruusluokka 10–20 käyttökelpoista omaa ohitusta riittää kokeilemaan pieneksi rajattua autokohtaista siirtymää, ei oman verkon koulutukseen. Vähäinen näyttö vetää arviota takaisin yhteiseen malliin. |

Profiiliavain sitoo tiedon malliin ja osakokoonpanon tiivisteeseen. Osien tai renkaiden
muuttuessa tarkista uusi avain ja kykyjen kattavuus. Pidä yhteiset tyylin säädöt GE:n
`tune.json`:ssa ja auton fysiikka sen omassa profiilissa. Tehoarvio ja pito saavat
päivittyä ajossa nykyisillä mittausehdoilla. Lukitse malliversio ja tyylisäädöt
ajon alussa sekä manööverin ehdot päätöshetkellä. Vahdin tuoreet havainnot voivat
silti kiristää rajaa heti. [Profiilin avain ja validointi](../mod/fearless_driver/lua/common/fearless/profile.lua#L127) · [Profilointiohje](../README.md#näin-ajat-v03) · [Teholokerot](../mod/fearless_driver/lua/common/fearless/power.lua#L93) · [Käsiajon tehomittaus](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L10964)

## 4. Maailma pelikenttänä

| Piirre | Käyttökelpoinen lähde | Epävarmuus, jonka loki ja malli tarvitsevat |
|---|---|---|
| **Leveys ja reunat** | Graafin `hw` on puolileveys. Auton koettelu tarkistaa reunoja, korkeuseroa ja esteitä. L3a yhdistää GE:n saman maaston groundmodelin ulottumat auton säteisiin, ja `line.bounds` sekä `cons.validate` rajaavat pyyhkäisyn. | Kartan leveys, luodattu vapaa leveys, käytettävissä oleva oma kaista ja korille jäljelle jäävä tila ovat eri suureita. Kirjaa vasen/oikea, lähde, kattavuus, ikä, reunatyyppi ja seurantavara. Puuttuva säde tai materiaalimerkintä jää tuntemattomaksi. |
| **Kaistat ja risteykset** | Graafin reunojen kaistasuunta, yksisuuntaisuus, ajopuoli, solmujen liittymät ja haarat. `lanemode` vaihtaa käytettävää aluetta liikennekuvan perusteella. | Osa kaistatiedosta on johdettu säteestä. Earthin reitti voi jatkua paikallisgraafin ulkopuolelle pelkkänä GPS-geometriana. Myös GE:n komentobudjetti voi pudottaa materiaaleja ja liittymähaaroja. Kirjaa lähde, haarojen kattavuus ja reitin tuoreus. |
| **Näkyvyys ja mäki** | Staattiset näkölinjasäteet, reitin `z`, kaarevuus ja harjahavainnot. `reserve` mittaa ohituksen näkymää ja liikenteen varausta erikseen. | Staattinen säde ei mittaa ajoneuvoja; tarvitaan erillinen liikennekuva. Harja, este, sädebudjetti ja puuttuva maailma voivat lyhentää näkyvää osuutta eri tavoin. Kirjaa peittäjä, tutkittu pituus, ikä ja laskennan syy. |
| **Pinta** | Pyörien kosketus ja opittu pito nykyisellä pinnalla. GE:n `matext` ja auton luotaus tukevat samaa pintaa olevan levennyksen arviota. | Nykyinen pyöräkosketus kertoo eri asian kuin edessä oleva pinta. GE:n materiaalitieto voi puuttua, esimerkiksi mesh-osuudella. Erota tunnettu kosketuspinta, ennakoitu pinta, sekakosketus ja tuntematon. |
| **Liikennetiheys** | `mapmgr.getObjects()` ja `vtraffic` tuottavat noin 10 Hz:n seurannan; johda näkyvän matkan määrä, liidit/jonot, vastaantulijat ja risteävät sekä vastaantuloväli. | Laske tiheys suhteessa katettuun matkaan. Sama id voi respawnata uutena sukupolvena. Tyhjä, ikääntynyt tai vajaa näkymä tarvitsee oman tilansa. Staattinen säde ei paikkaa sitä. |

[Paikallis- ja GPS-reitti, graafi ja säteet](api-notes.md#11-beamngearth) · [GE:n materiaali- ja komentobudjetti](../mod/fearless_driver/lua/ge/extensions/fearless/main.lua#L1087) · [Reunakoettimen budjetti](../mod/fearless_driver/lua/common/fearless/edge.lua#L79) · [Liikenteen sukupolvet](../mod/fearless_driver/lua/common/fearless/traffic.lua#L60)

**0.4.12 osoittaa, miksi leveys ja virhevara pitää pitää erillään.** Kartalla 3,8 m:n
levyinen tie (`hw=1.9`) antoi yhdessä kohtaamisessa 4,7 m:n luodatun leveyden.
Toisissa kohdissa 7,6 m:n karttaleveys oli luotausta suurempi. Kohtaamisessa ge_t
394–401 `meetStep` kirjasi `fits`, mutta `narrowRoom` antoi estetylle näytteelle
0 ennen kuin tarkisti auton todellisen lähireunan. Tämä aiheutti jarrutuksen noin
37 m/s:stä nollaan. Erillisessä virheessä ohituksen valmistelu ja kova ajoneuvopysähdys
saastuttivat normaalin linjaseurannan p95-varan (0,72 → 2,29 m), jolloin 7,6 m:n tie
näytti liian kapealta. Myöhemmin ohituksen paluu nosti toisen ikkunan p95:n 0,03 → 4,21 m,
ja seisonta jäädytti ikkunan. Virhe saattoi estää kierron noin 70 s:n ajan.
Toisaalta ge_t 230–234 vastaantulevalle kaistalle ilmestynyt auto oli aito uhka,
vaikka `crossing`-nimi oli vanhentunut. Käytä nämä tapaukset regressioina ja
merkitse niiden piirteet ja näytteet viallisiksi ennen opetusta. [5.12. pelitesti](../HANDOFF.md) · [Seurantaikkunan kelpoisuus](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L5939) · [Kapean tien tilalaskenta](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L8872)

**Yleistä tuntemattomille teille.** Jaa data reittiperheisiin, kuten avoin
maantie, mäkinen kapea tie, taajama ja irtopinta. Pidä sama tie, vastasuunta ja
lähiympäristö poissa eri jaoista ja arvioi myös uusi alue. Käytä mallissa ajoneuvo-
tai reittipaikallista geometriaa. Aidosti tuntemattomalla pinnalla tai liian lyhyellä
havainnolla palaa nykyiseen sääntöön. Earthin rebase ja reitti-ikkunan vaihto eivät
saa muuttaa liikennetunnuksia tai synnyttää etenemistä. Geometria tunnistetaan
paikallisen kehyksen ja reittiversion avulla.

**L5 merkittyihin paikkoihin.** Merkittyyn rataan tai reittiin yhdistetään suunta,
vakaa geometriatunniste (Earthissa georeferoitu reitti), versio ja auton/pinnan
havaintohistoria. Tallenna jarrutuspiste, linja, kaarrenopeus, toteutunut pito ja
huonot reunat. Asiakkaan haamu auttaa löytämään ajallisesti paremmat mutkat.
Tallennettu paikka ehdottaa linjaa tai koettelun kohdetta, ja tuore havainto
vahvistaa vapaan käytävän. Etenkin osuma tai muuttunut karttageometria estää vanhan
hyvän merkinnän käytön. Tavalliset kertareitit kasvattavat yleistä aineistoa.
[Asiakkaan L5-linjaus](learning-plan.md#10-tuotekysymykset-asiakkaan-vastaukset-2026-12-04)

## 5. Valmistelut ennen verkkoa

1. **Lukitse vertailutaso ja korjaa tunnetut havainnointivirheet.** Aja 0.4.12:n
   tapaukset ja korjatun version kohdennetut Lua-regressiot. Merkitse vanhan datan
   kapea-pysähdys, seurantavaran saastuminen, respawn ja vanhentunut luokka. **Valmis,
   kun** jokaiselle on selitetty päätösketju ja toimiva regressiotesti, ja korjatusta
   PC-ajosta löytyy sekä aidon vaaran pysäytys että reipas läpiajo vastaavassa
   vapaassa tilassa. Nykyiset diagnostiikat: [HANDOFF](../HANDOFF.md) ja
   [hyväksymistesti](../README.md#hyväksymistesti-pelissä-0412).

2. **Lukitse piirteiden sopimus ja tapahtumayksikkö.** Versioi erikseen piirre-,
   lopputulos-, pisteytys- ja malliskeema. Dokumentoi järjestys, yksikkö ja suunta,
   lähde, kellonaika simulaatiossa, normaali vaihteluväli, puuttuvan arvon merkintä
   ja kelpoisuus. Käytä tunnuksia tiedosto/ajo/varjo, ehdokas, manööveri, kohde-id
   ja sukupolvi, reitti-ikkuna sekä profiili-, modi-, sääntö- ja malliversio.
   **Valmis, kun** Lua ja Python tuottavat samasta testinäytteestä saman vektorin
   ennen lopputulosta, tunnistavat virheellisen kaavaversion ja erottavat nollan
   puuttuvasta. [Nykyiset yksiköt](protocol.md#units-and-frames) · [GE-lokin kirjoittaja](../mod/fearless_driver/lua/ge/extensions/fearless/log.lua#L248)

3. **Lokita todelliset päätökset ja niiden seuraukset.** Jokaisesta arvioidusta
   vaihtoehdosta päätöshetkellä koko mallivektori, käytössä olleet rajat, sääntötulos,
   valittu toiminto ja esteet. Ikkunaan odottaminen, valmistelu, sitoutuminen,
   kaistan ylitys ja paluu ovat eri vaiheita. Päätöstä myöhemmin täydentää samalla
   tunnuksella mitattu toteuma, kuten odotusaika, todellinen koriväli, liidin
   liikkeellelähtö tai vahdin puuttuminen. Toistuvat ruututuomiot ryhmitellään,
   mutta päätöshetken muuttuvat piirteet säilytetään. **Valmis, kun** jokainen
   AI- ja varjotestin ehdokas voidaan yhdistää joko lopputulokseen tai nimettyyn
   puuttumissyyhyn (hylättiin, reset, override, kadonnut rata, loppunut ajo).
   Harjoittele yhdellä tiedostolla, jossa on kaikki tapaukset ja myös
   keinotekoinen lokiaukko. Nykyinen `opp`-loki on pohja, varmista kaistaraja myös
   varjossa. [Ohituksen vastakaistaloki](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L3080) · [Varjoloki](../mod/fearless_driver/lua/vehicle/extensions/fearless/vwatch.lua#L277)

   **Toteutus v1 (päätös 2026-12-05, ajo kaahari-0413).** Kaksi uutta tapahtumaa, molemmat
   vown → GE-loki tavallisena `c.send(nimi, runId, f)`:
   - `dec` = päätöshetki. Kentät: `dv` (päätösskeeman versio, 1), `kind` (`pass` | `meet`),
     `fv` (piirreversio lajia kohden, ohitus 1), `did` (päätöstunnus, ajon sisäinen laskuri
     `p<n>` / `m<n>`; yksilöivä avain on tiedosto + `runId` + `did`), `seq` (1, 2, … saman
     `did`:n sisällä), `tgt` + `gen` (kohdeauto ja sen sukupolvi), `act` (ohitus: `wait` |
     `start`; kohtaaminen: `go` | `slow` | `stop`), `why` (sitova raja: hylkäyksen syy tai
     aloituksen `sight_by`) ja `x` (piirteet nimi → luku SI-yksiköin; totuusarvo 0/1;
     **puuttuva piirre jätetään pois**, joten nolla ja puuttuva erottuvat).
   - `dec_out` = lopputulos, tasan yksi per `did`: `res` (ohitus: `done` | `abort` | `back` |
     `gone` = kohde poistui ilman aloitusta | `end` = ajo päättyi), `t_wait` (ensimmäisestä
     `dec`:stä aloitukseen tai loppuun), `t_man` (aloituksesta loppuun), `gap`, `onc_t`
     (mitattu vastaantulijan aikaväli paluussa, jos `opp leave` osui jaksoon), `dmg`
     (vaurion kasvu jakson aikana), `why` (keskeytyksen syy).
   - **Ryhmittely:** ohitustilaisuus = yksi `did` johtoautoa (id + sukupolvi) kohden ensimmäisestä
     arviosta aloitukseen tai kohteen poistumiseen. Uusi `dec`-rivi vain, kun `act` tai `why`
     vaihtuu, ja aina aloituksessa; ruututuomioita ei toisteta. Lokikoko mitataan
     `test_log`:n kokobudjetilla (≤ 16 000 B/s).
   - **Ohituksen piirteet fv 1** (vain jo laskettuja arvoja, ei uutta laskentaa): `v`, `vL`,
     `gapL` (väli johtoon), `ids` (ohitettavien määrä), `gapMode` (0/1), `dPass`, `tPass`,
     `sight`, `need`, `needSpawn`, `boldMin`, `div`, `marginA`, `marginB`, `okB` (0/1),
     `tm`, `vt`, `vlat`, `hw` (tien puolileveys). Varhaiset hylkäykset (`busy`, `horizon`,
     `rebuild`) kirjaavat vain sen, mitä on laskettu.
   - **Ohituksen toteutus (osa A, fca6b11):** `VEH.passDecision*` vown.lua:ssa; yksi avoin
     ohituspäätös kerrallaan (`st.passDecision`). Aloitettu päätös suljetaan `done`/`abort`/`back`
     -tietueesta; jos ohitus katoaa ilman niitä, `res = abort`, `why = lost`. `onc_t` odottaa, kunnes
     jakson sisällä alkanut paluu vahvistuu (`opp leave`). Kuljetus: vdrive `send` käyttää kenttää
     `kind` viestin nimenä, joten `dec`:n laji kulkee `decision_kind`-kenttänä ja GE palauttaa sen
     JSONL:ään `kind`-kentäksi.
   - **Kohtaaminen (osa B):** päätöstunnus `m<n>` avataan, kun `meet_sample`-tietue syntyy
     (kapea kohtaaminen vastaantulijan kanssa), ja sama `did` kulkee `meet_sample`-riville, joka on
     lopputulos (`dec_out` ei tule kohtaamisille). `act`: `stop` (kapea pysähdys `narrow_stop`,
     peruutus `backoff`, ajoneuvovahti `veh_guard`), `slow` (kohtaamiskatto, `why = cap_<lähde>`),
     muuten `go` (`why = free`). Uusi rivi aina `act`:n vaihtuessa; pelkkä `why`:n vaihto vasta
     1 s (`VEH.DEC_WHY_S`) edellisestä rivistä, koska katon lähde voi vaihdella gap/gap_lo.
     Piirteet fv 1: `v`, `onc_v`, `d`, `hw`, `own_w`, `onc_w`, `strip`, `holds`, `cap`, `capGap`,
     `room`, `need`, `standing`, `oncStill`, `k_fgap`, `k_nmeet`, `k_fastv`.
   - Python lukee `x`:n piirrelistan järjestyksessä (`brain/`-rakentaja, kohta 4); tuntematon
     `dv`/`fv` hylätään syyllä.

4. **Tee aineiston rakentaja `brain/`:iin.** Lue PC:n alkuperäiset JSONL:t
   virtana `tools/fetch_logs.sh`:n jälkeen. Käytä nykyisiä raporttilukijoita
   vertailuun. `brain/acceptance/log.py` ohentaa telemetriaa, joten opetuspiirteet
   tarvitsevat oman, täsmällisen lukunsa. `brain/session_log.py` kirjaa
   Mac-UDP-liikenteen `dir/t_wall/addr/msg`-kuoreen ja `brain/protocol.py` on
   v0:n langan protokolla. Pelin paikallinen JSONL ja simulaatiokello ovat
   ensisijainen aineisto. Tee versionhallintaan sopiva manifesti aineiston
   lähteistä, poimintaversiosta ja hylkäyssyistä, painot ja johdettu aineisto
   suunnitelman `data/learn/`-polkuun sovituin julkaisu-/säilytysrajoin.
   **Valmis, kun** sama syöte rakentuu identtisiksi riveiksi kahdesti, huonot
   ja katkaistut rivit ovat laskettavissa ja poiminnan määrät täsmäävät
   raportteihin sovitulla määritelmällä.

   **Toteutus v1 (2026-12-05, ajo kaahari-0413):** `python3 -m brain.dataset <lokit> [--all]
   [--since] [--out data/learn] [--val-frac 0.2] [--no-write]` (`brain/dataset/`). Rivilähteet:
   `ai_pass` (`dec` + `dec_out`), `ai_meet` (`dec` + saman `did`:n `meet_sample`, mukana
   `needless`), `hand_pass` (asiakkaan ohitus, piirteet paritetusta `w_pass`-tuomiosta, `clean`,
   `too_cautious` = puhdas ohitus jonka AI olisi hylännyt) ja `hand_skip` (AI olisi ohittanut,
   asiakas ei). `fsrc` erottaa piirrelähteen (`dec` / `w_pass`); `w_pass`-kuvaus fv 1 -nimiin ja
   rivit vwatch/watch.lua:ssa on `brain/dataset/hand.py`:n docstringissä (`div` ← `dDiv`;
   `boldMin`, `marginA/B`, `okB`, `tm` puuttuvat käsiriveiltä). Jako: ryhmä `sessio|auto`
   (sessio = tiedoston aikaleima), val = sha1-järjestyksessä ensimmäiset ⌈0,2·n⌉ ryhmää. Manifesti:
   syötteiden sha256, versiot, määrät ja hylkäyssyyt; ei kellonaikoja, joten kaksi ajoa tuottaa
   identtiset tavut. 5.12. loki: 20 `hand_pass` (13 puhdasta, 6 `too_cautious`) + 2 `hand_skip`,
   0 AI-riviä (0.4.12 ei vielä kirjoita `dec`-rivejä). Rivien viimeisin `wx`-sää (BeamNG.Earthin
   sää, ks. api-notes §11c) tulee sarakkeina `wx_on`, `wx_rain`, `wx_snow`, `wx_tempC`, `wx_code` (puuttuu = lokissa ei
   `wx`-riviä; `BUILDER_VERSION` 2), joten märät ja lumiset ajot voi erottaa kuivista. [PC-lokien haku](../tools/fetch_logs.sh) · [Raakalokin lukija](../brain/acceptance/log.py#L98) · [UDP-istuntoloki](../brain/session_log.py#L26) · [Wire-versio](../brain/protocol.py#L10)

5. **Validoi erillisillä ajoilla, autoilla ja teillä.** Jaa ensin kokonaiset
   pelisessiot (käsin ja AI samassa ryhmässä), sitten varaa erilliset testit
   uusille autokokoonpanoille ja teille. Pidä lähes samasta tilanteesta tehdyt
   toistot ja saman reitin kierrokset yhdessä. Normalisointi, kalibrointi ja
   kynnys valitaan opetus- ja validointijoukoilla. **Valmis, kun** raportti
   näyttää määrät ja puuttuvat tietoluokat per jako, uusien autojen ja teiden
   tulokset sekä erilliset käsin/AI-jakaumat. Lukittua testijoukkoa käytetään
   vasta vertailuun.

6. **Kerää riittävästi episodeja kohteittain.** Alla olevat määrät ovat ehdotettuja
   ensimmäisen pienen mallin portteja. **Valmis, kun** tavoitemäärä ja
   poikkeustapausten kattavuus saavutetaan, pidetyssä aineistossa on oikeasti
   vertailtavia tapauksia ja ryhmitelty epävarmuus näkyy raportissa.

   | Kohde | Alustava tavoite ennen ajoon kytkentää |
   |---|---|
   | Ohitus | 300–500 arvioitua, itsenäistä tilaisuutta, joista vähintään 150 toteutunutta yritystä ja noin 40–60 keskeytystä / niukkaa paluuta / vauriotapausta yhteensä testiajoineen. Vähintään 100 paritettua käsiohitusta sekä tarkoituksella ohittamatta jätettyjä tilaisuuksia. Raportoi vakavat luokat erikseen. |
   | Kohtaaminen / odotus | 300 kohtaamista, joista vähintään 100 käsin ja 50 aidosti kyseisellä nopeuskatolla rajattua tai eri tavoitevauhdilla kokeiltua. Jonon odotus omaksi kokeeksi, aluksi 50–100 ehjää tai sensuroitua episodia ja riittävästi toteutuneita liikkeellelähtöjä. |
   | Mutka | 500–1 000 kaarta ennakkopiirteineen. Vähintään 50 rajan tuntumassa ajettua tai aikaa maksavan luiston sisältävää tapausta, eri nopeuksilla ja vähintään kahdella pinnalla. Nykyisellä `bend`-valinnalla viiden näytteen loki per 16 min jää tästä kauas. |
   | Auton mukautuminen | Vähintään 4–6 erilaista kokoonpanoa kokonaisuudessa, vähintään yksi kokonaan pidettynä ja riittävä teho-/pitokattavuus jokaiselle käytettävälle nopeusalueelle. 10–20 omaa kelvollista ohitusta per auto on ensimmäisen rajatun korjauksen tavoite. |

   **Näytetarve 2026-12-05 (ajo kaahari-0413, tehtävä 6).** Opittua ohituspäätöstä ei vielä
   koulutettu: aineistossa on 0 AI-päätösriviä (0.4.12 ei kirjoita `dec`-rivejä) ja 20
   käsiohitusta yhdestä sessiosta ja yhdellä autolla. 20 riviä ja yksi jakoryhmä (`sessio|auto`)
   eivät riitä edes logistiseen regressioon, koska validointijoukkoa ei voi erottaa.
   Arvio perustuu 5.12. lokiin (`beamng_earth_20261204_235607`, 28 min: AI ajoi 16,3 min ja
   asiakas käsin 11,3 min, varjo päällä 344 s):

   | Mittari | 5.12. (yksi sessio) | Tahti | Portti (yllä) | Tarve |
   |---|---|---|---|---|
   | AI:n ohitusyritykset | 31 (ok 12, ab 8, back 11) | ~115 / h AI-ajoa | ≥ 150 | ~1,3 h AI-ajoa |
   | Keskeytykset + niukat paluut | 19 | ~70 / h | 40–60 | ~0,8 h (täyttyy ensin) |
   | Arvioidut ohitustilaisuudet | ei mitattu (`dec` puuttui) | arvio 2–3 × yritykset | 300–500 | ~1–2 h AI-ajoa |
   | Paritetut käsiohitukset | 20 (13 puhdasta, 6 `too_cautious`) | ~3,5 / min varjoa | ≥ 100 | ~30 min varjoa, ~1 h käsiajoa |
   | Käsikohtaamiset | 31 | ~2,7 / min käsiajoa | ≥ 100 | ~40 min käsiajoa |
   | Autot | 1 (sbr) | — | 4–6 kokoonpanoa | ≥ 3 eri autoa |

   **Tarve:** noin **4–6 samanlaista pelisessiota 0.4.13:lla** (kukin ~30 min: noin puolet
   AI-ajoa, puolet käsiajoa varjo päällä), yhteensä ~1,5–2 h AI-ajoa ja ~1 h käsiajoa,
   **vähintään kolmella eri autolla** ja useammalla tiellä. Silloin `sessio|auto`-ryhmiä on
   ≥ 4 ja validointiin jää kokonainen ryhmä. Ensimmäinen 0.4.13-sessio kalibroi arvion:
   `python3 -m brain.dataset data/pc/logs --all --no-write` näyttää todelliset `dec`-määrät
   (tilaisuudet = `ai_pass`-rivit). Kun ohitusportti täyttyy, seuraava askel on kohta 8:
   logistinen regressio Macilla, painot Lua-taulukoksi ja ennuste varjossa säännön rinnalla.

   **Kalibrointi 2026-12-05 09:20 (ensimmäinen 0.4.13-sessio, `beamng_earth_20261205_092007`, etkk, 10 min AI-ajoa,
   sää pois, mutta Earthin Experimental-talvi oli 1.11.0:ssa oletuksena päällä; asiakas kytki sen pois 5.12. ~09:40,
   pinnoista 2 % jäätä):** 50 ohitustilaisuutta (`did`), joista 33 aloitettua (done 18, back 12, abort 3) ja 16 `gone`; odotus
   p50 7,4 s, 8 `dec`-riviä per tilaisuus (enintään 40). Tahti ~300 tilaisuutta ja ~200 yritystä tunnissa, eli
   enemmän kuin arvioitiin: ohitusportti (300–500 tilaisuutta, ≥ 150 yritystä) täyttyy ~1–1,7 h:n AI-ajolla.
   Käsiohituksia ei tässä sessiossa ollut, joten ≥ 100 paritetun käsiohituksen portti on nyt pullonkaula.

7. **Tee offline-toisto ja virheiden selaus.** Testaa nykyisen säännön toisto
   talletetulla päätösvektorilla ja laske, mitkä ehdokkaat vaihtuvat ja miksi.
   Käytä `tests/lua/fake_world.lua`:ta koko päätöspolun testiin. Tee selaus
   tiedostoajasta suoraan tapahtumaketjuun, piirteisiin, vahdin vetoihin,
   päätösten erimielisyyteen ja epäselvään lopputulokseen. Hyödynnä nykyisiä
   `meets`, `overtakes`, `bends`, `score` ja `tune`-raportteja.
   **Valmis, kun** 0.4.12:n `fits`/stop, paluup95 ja varjon kolme
   näkyvyyshylkäystä löytyvät kohdistetusti ja virheluokan voi vahvistaa.
   Offline-toisto arvioi päätöstä ja ennusteen laatua havaituilla tuloksilla.
   Vaihtuneen päätöksen seuraus mitataan pelissä.

8. **Tee Lua-varjo, joka arvioi samat ehdokkaat.** Python stdlib riittää ensimmäisiin
   vertailuihin. NumPy vasta, kun koulutus tai laskenta sitä tarvitsee; PyTorch
   vain perustellulle isommalle kokeelle. Vie syötejärjestys, skaalaus, painot,
   malliversio ja testivektorit Lua-taulukkona. Tarkista taulukon koko, mallin muoto,
   äärellisyys ja piirreversio kerran ladatessa. Pidä painot omana versionaan ilman
   lisäkuormaa jokaisen GE:n reitti-ikkunan tai autoprofiilin siirtoon.
   **Valmis, kun** Lua 5.1/LuaJIT ja Python vastaavat testivektoreihin sovitulla
   toleranssilla, rikkinäiset painot ohitetaan, varjon päälle/pois kytkentä
   ei muuta ohjauspäätöksiä samoilla syötteillä ja PC:n mittaus alittaa budjetin.
   [Nykyinen varjokytkin GE:ssä](../mod/fearless_driver/lua/ge/extensions/fearless/main.lua#L1969)

9. **Sovi hyväksyntämittarit ja A/B ennen ajoon kytkentää.** Vaihda vain yksi komponentti.
   Vertaa samalla autolla, reitillä, alkuprofiililla ja liikenneasetelmalla, vuorottele
   versioita. Molemmille jäädytetty lähtötilanne ja kirjattu siirtymä mahdolliseen
   ajonaikaiseen oppimiseen. Raportoi simulaatioaika ja maaliinpääsy, takanaolon
   p50/p90 ja yli 2 s:n episodit, todennettavasti turhat pysähdykset, ohitusyritykset,
   todellinen paluu, kolarit/läheltä piti per yritys ja 100 km, vauriot,
   kylkivälin p10, kohtaamisnopeus sekä vahdin veto- ja paluutoiminnot.
   **Valmis, kun** pidetyssä datassa yksinkertainen vertailumalli on mukana,
   PC:llä samat syötteet kattavat turvavahtien regressiot ja A/B näyttää vähemmän
   turhaa viivettä hyväksytyllä kolarien/niukkojen paluiden vaihtokaupalla.
   Pieni aineisto: näytä lukumäärät ja hajonta, älä päättele riskittömyyttä nollasta.
   Malliversio voidaan palauttaa valikosta tai asetuksesta. [Nykyiset ajon raakamittarit](../brain/acceptance/score.py#L436)

## 6. Säännöt ja rajat

**Pidä pysyvästi koodissa** auton mittoihin ja pitoon perustuva pyyhkäisytila,
pysähtymismatka reaktio- ja havaintoviiveineen, kaltevuus, sokean mutkan ja harjan
miniminäkymä, ohituksen varausverhon ja todellisen paluun tarkistus, staattinen
este- ja ajoneuvovahti, epäkelvon liikennekuvan varatoiminta, `stopCap` ja välitön
pitoleikkaus. Pidä pelaajan haltuunotto, vaurio- ja jumivahti sekä turvallinen
keskeytys-/paluupolku koodissa. `stopCap` ei nouse mallin luottamuksesta.
Nykyinen jarrukyky voi palautua mitatulla näytöllä alentuneesta tilasta enintään
fysiikan peruskattoon; tämä on nykyinen jarrukykyseuranta. Mallin ehdottama
rohkeus ei avaa havaitsematonta tietä, siirrä kaistarajaa tai muuta sitä, mikä
lasketaan havainnoksi. [Jarrukyvyn rajaus](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L488) · [Jarrukyvyn mittaus](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L1184) · [Nopeusprofiili ja harja](../mod/fearless_driver/lua/common/fearless/speed.lua#L123) · [Pitoarvion välitön leikkaus](../mod/fearless_driver/lua/common/fearless/grip.lua#L680)

| Nykyinen vakio | Ehdotus |
|---|---|
| `STAND_WAIT_S=3.0`, `STANDOFF_S=2.0` | Jo säädettävät, nykyvälit 1–6 s ja 0,8–5 s. Pidä erillään `GUARD_STAND_S=2.0`:sta, joka on vahdin kiinteä vapautusehto. Sovita jonon odotus liikkeellelähtöjen ja kesken jääneiden mittausten perusteella. [tune.lua:52](../mod/fearless_driver/lua/common/fearless/tune.lua#L52) · [vown.lua:7562](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L7562) |
| `meetFreeGap=0.6` m ja `meetFastV=30` m/s | Ensisijainen nopeuskäyrän säädin. Ensimmäinen on jo varjossa 0,2–1,2 m:n välillä. `narrowSpare=0.15` m/puoli vaikuttaa mahtumiseen ja `narrowMeet=12` m/s on varakatto epävarmassa kohtaamisessa. Pidä nämä erillään säätimestä. [style.lua:123](../mod/fearless_driver/lua/common/fearless/style.lua#L123) · [vown.lua:3517](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L3517) |
| `boldSightSlack=160` m, `boldSightShare=0.1`, seisovalle `boldSightSlackStill=40` m | **Paljon käsin säädetty.** Ennusta pehmeä näkyvyysvara havaintokattavuudella ja paluuajan arviolla. Säilytä harjan veto, tuoreus ja `boldNeed`-minimi. `boldViewT=1.6` s on nykyisin osa kovaa minimiä, vaikka L2 listaa sen oppimisnupiksi. Jos pehmeää lisävaraa kokeillaan, erota se ensin selvästi kovasta 1,6 s:n laskusta. [style.lua:66](../mod/fearless_driver/lua/common/fearless/style.lua#L66) · [reserve.lua:583](../mod/fearless_driver/lua/common/fearless/reserve.lua#L583) |
| `passMargin=30` m, `spawnPad=10` m, `passDividerT=0.15` s | **Paljon käsin säädetty.** Käytä aluksi mallin piirteenä ja testaa yksi päätöksen pehmeä marginaali kerrallaan. Anna aloituksen ja `lock`-vaiheen käyttämien mallien selittää sama vaihtoehto. Pidä näkyvän vastaantulijan varaus ja `reserveTail=0.5` s:n vähimmäissuoja koodissa. [style.lua:23](../mod/fearless_driver/lua/common/fearless/style.lua#L23) · [style.lua:47](../mod/fearless_driver/lua/common/fearless/style.lua#L47) · [style.lua:87](../mod/fearless_driver/lua/common/fearless/style.lua#L87) |
| `passGap=5` m, `minGap=4` m, paluun `min(minGap, passGap/2)=2.5` m | **Paljon käsin säädetty ja kytköksissä eri tehtäviin.** Havaittu 0.4.12:ssa. Erota normaalin seurannan alaraja ja geometrisesti sekä jarrutuksella hyväksytty paluupaikka. Malli voi pisteyttää sallitut aukot (etu/takaliike, jarrutustarve, paluun kesto), ei ohittaa nykyistä konfliktisuojausta. [style.lua:10](../mod/fearless_driver/lua/common/fearless/style.lua#L10) · [vown.lua:11786](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L11786) |
| `RACE_LOOSE=0.8`, `RACE_PAVED=0.7` | **Paljon käsin säädetty.** Opi tavoiteltu pito-osuus tai fysiikkanopeuden korjaus puhtaista ja kustannuksellisista kaarista. Pidä todellinen pitoleikkaus ja ellipsin hetkellinen raja ennallaan. [grip.lua:329](../mod/fearless_driver/lua/common/fearless/grip.lua#L329) |
| `TURN_HOLD_MAX_S=8` s, `MEET_STRIP_OVER=0.5` m | Ensimmäinen on myöhempi odotusajan kandidaatti. Toinen liittyy runkokaistan luokitteluun. Korjaa mitta, mm. liittymän `hw` vs `hwN`, ennen kokeilua. Pidä L3b:n `L3B_CUT` ja `TURN_LANE_WIDE` erillisinä geometriahankkeina. [vown.lua:3561](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L3561) · [vown.lua:4855](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L4855) |

Rajat koskevat sekä mallin ulostuloa että itsesäätöä. Säätö käyttää vain havaintoja,
joissa kyseinen nuppi todella sitoi. Rohkaise usean kelvollisen näytteen perusteella
pienin askelin. Kontakteista tai todennetusta riskistä seuraa suurempi korjaus ja
jäähy. Jätä epäselvä lopputulos säätämättä. `PASS_AGE0=0.5` s ja mitattu
valmistelun ikä ovat viiveen instrumentointia. Älä sotke niitä rohkeuteen.
[Itsesäädön linjaus ja toteutuneet muutokset](self-tune-plan.md#9-opus-kritiikki-412-ja-päätökset-korvaa-ristiriitaiset-kohdat-yllä) · [Päätösviiveen vakiot](../mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua#L1469)

## 7. Riskit ja sudenkuopat

| Riski | Torjunta |
|---|---|
| **Palkkion kiertäminen.** Auto voi kerätä ohitusaloituksia, nollata armonaikaa, päättää ajon törmäykseen tai jäädä varovasti odottamaan. | Aika ja eteneminen ratkaisevat, ohitusmäärä on raakaluku. Mittaa yhtäjaksoiset liidi- ja viive-episodit, yhdistä duplikaatit ja käsittele maaliin pääsemättömät erikseen samalla aikahorisontilla. Tarkista aina raakaluvut painotetun tuloksen rinnalla. |
| **Asiakkaan ja AI:n tilajakaumat eroavat.** Käsiajo saapuu ohituksiin eri vauhdilla, reagoi pidemmällä kokemuksella ja näkee kamerasta muutakin kuin säteet. | Jaa lähteet, käytä käsiajoa tyylin ja erimielisyyksien arviointiin. Kerää AI:n omista erimielisyyksistä asiakkaan valinta (DAgger) ja testaa rajattuja vaihtoehtoja suljetussa silmukassa. |
| **Virheellisen sääntöajon oppiminen.** 0.4.12:n turhat stopit näyttävät vauriottomilta onnistumisilta. | Merkitse tunnettu vikaketju ja sitova raja. Käytä näitä diagnostiikassa ja regressioissa. Sovita vain rajat, jotka kyseinen näyte todella haastoi. Suuri valmiiksi mitattu väli voi olla seurausta pysähtymisestä tai vastaantulijan väistöstä. |
| **Luasta loppuu ruutuaika.** JIT:n käynnistys, säteet, muistiallokaatio ja lokitus voivat maksaa enemmän kuin kertolaskut. | Laske kerran tuoretta ehdokasta tai uutta mutkaikkunaa kohti, lähtökohtaisesti korkeintaan 10 Hz päätöspolussa, käytä uudelleen tauluja ja hyödynnä olemassa olevat säteet. Ensimmäinen kokeilu esimerkiksi 16 syötettä, yksi 8 yksikön piilokerros ja yksi ulostulo (136 painokertolaskua), jos lineaarinen malli häviää. Ehdotettu aloitusbudjetti PC:llä alle 0,10 ms p95 ja 0,25 ms p99 lisätyötä ruudulta kaikkine jalostuksineen. Mittaa kylmäkäynnistys, tiheä liikenne ja raskas Earth-alue yhdessä. |
| **Epädeterminismi.** Liikenteen respawn, kvantisoitu luotaus, ruutuaika ja Earthin lataus muuttavat tilannetta. | Ensiksi vertailu käsikirjoitetulla liikenteellä vakiokartalla. Earthin A/B:ssä toistot, vuorottelu, versiot ja alkuehdot lokiin, ja raportoitu hajonta. |
| **Ylisovitus ja datavuoto.** 564 varjotuomiota voi kattaa vain 20 ohitusta, ja tunnettu auto tai mutka voi toistua molemmissa jaoissa. | Painota tilaisuuksia, ryhmittele auto/reitti/ajo. Pidä tulevat tiedot pois piirteistä ja luotettavuusarvio erillään mallin todennäköisyydestä. Vertaa kalibrointia ja erimielisyystapauksia. Jätä MLP pois, jos pidetyllä ajolla etu ei toistu. |

## 8. Ehdotettu tiekartta

Työmäärät ovat kehityseriä, joiden päälle tulevat PC-ajot. Aineiston määrä ratkaisee,
milloin seuraavaan vaiheeseen kannattaa siirtyä.

| Vaihe | Koko ja aineisto | Mitä asiakas testaa |
|---|---|---|
| **0. Korjattu perusajo ja pisteet** | 1–2 erää. Korjattu p95, narrow-tilan ristiriita, respawn ja 2 s:n armonaika. | Aja SleeperSahkolla 2 × 15–20 min tunnetulla Earth-osuudella. Ensimmäinen 0.4.12-loki säilyy vertailuna. Toista kapea kohtaaminen, jonon kierto ja myöhäinen paluu. |
| **1. Päätösdata ja analyysi** | 2–3 erää. Piirresopimus, aloitus/lopetusliput, pisteytys, selaus ja aineiston rakentaja. Jätä vanhat lokit raakamittareille ja laadulliseen seulontaan, ellei vaadittu tieto ole ehjä. | Aloita 6–10 varjoajolla, 15–20 min kerrallaan, sekä vähintään 4 samalla autolla ja samantyyppisellä reitillä ajetulla AI-ajolla. Vaihtele autoa (tehokas, hidas, leveä tai raskas, heikkopitoinen) ja tilannetta (avoin ohitus, harja, liikkuva ja seisova jono, kapea kohtaaminen, risteys, asfaltti ja irtopinta). Aja myös hetkiä, jolloin päätät odottaa. |
| **2. Ensimmäiset mallit ja rajattu säätö** | 1–2 erää per komponentti. Ohitus L2/L6 ja kohtaaminen L2b/L2c. Kynnys ja rajattu regressio tai logistinen malli ensin. Täydennä puuttuvat riskit ja autot §5:n taulukon mukaan. | Katso 20–30 selkeää erimielisyyttä varjosta ja merkitse, missä olisit yrittänyt samalla tilannekuvalla. Tee rajatuille tilanteille vähintään 10 paritettua A/B-toistoa per pääskenaario aluksi. Lisää toistoja, jos hajonta peittää erot. |
| **3. Mutkat ja merkityt radat** | 1 erä parempaan L4a-näytteeseen, 1–2 erää L4b/L7:n malliin. L5 erillinen usean erän työ. Hae rajaa ensin vakiokartalla ja pidä eri mutkia Earth-validointiin. | Aja 2–3 kierrosta kumpaakin suuntaa kahdella merkityllä osuudella ja vähintään kahdella hyvin erilaisella autolla. Ota yksi hallittu pitokoe, jossa sama mutka ajetaan pari kertaa eri sisääntulonopeudella. |
| **4. Yöajo ja mahdollinen RL** | 1 erä resetin ja nopeuden todentamiseen. Automaatio ja mallikoe omana työnään, jos valmiita episodeja syntyy riittävästi. | Sovi PC:n käyttö, kokeile ensin yksi valvottu vakiokartta-ajo ja tarkista ensimmäisten 30–60 toiston laatu. Earthiin myöhemmin yksi lämpimän välimuistin koe ja eri alueen hyväksyntä. |

## 9. Avoimet tuotekysymykset asiakkaalle

1. Millaisen pelitestissä mitatun vaihtokaupan hyväksyt julkaisulle, jos uusi
   versio roikkuu vähemmän mutta kolarit tai alle sekunnin paluut yleistyvät?
2. Miten rohkeussäätimen pitäisi näkyä pelissä: yksi yhteinen oletustyyli,
   pelaajan säätämä ohituskynnys vai erilliset liikenne- ja ratatyylit?
3. Saako uudella tai muuttuneella autolla aloittaa heti sääntöajolla ja avata
   täyden rohkeuden mitatun kyvyn karttuessa, vai haluatko valinnaisen tai
   pakollisen profiiliajon ennen ensimmäistä rohkeaa ajoa?
4. Mitkä ensimmäiset auto- ja tieyhdistelmät ratkaisevat sen, tuntuuko tämä
   omalta ajotyyliltäsi? Esimerkiksi nopea maantie, kapea kohtaaminen ja sora.
5. Mitä merkityn reitin pitää näyttää ensimmäisessä L5-versiossa: kierrosaika,
   sektorikohtainen ero, oma ennätys ja/tai näkyvä haamu?
6. Saako PC:llä ajaa rajatun automaattisen yön yli -kokeen vakiokartalla,
   kun valvottu reset-testi on ensin läpäisty?

### Asiakkaan vastaukset 2026-12-05 (sanatarkasti)
1. "Lopulta kolareja halutaan välttää. Mutta käytännössä tähän asti ohittaminen on melkein aina ollut mahdollista, kun AI on jäänyt jumittamaan letkan perään."
2. "Aloitetaan nyt ensin yhdellä maksimaalisen rohkealla, peräti hullulla tyylillä, joka kuitenkin pyrkii pitämään auton ehjänä."
3. "Sanoisin että malli oppii uuden auton, kun ajaa sillä. Sitä ennen ei aja ihan täysiä sillä."
4. "Kaikki eri tiet."
5. "Ehkä reitin kierrosaika / A -> B kokonaisaika."
6. "Joo kyllä voidaan jättää kone X ajaksi tekemään ajoja"

## 10. Ensimmäinen ohitusmalli 2026-12-06: ei ajoon, ohituksen säännöt ensin

Skriptit `data/learn/explore_20261206/` (ei gitissä), puhdas Python, 5-osainen ristiinvalidointi sessioittain.

- **Onnistumismalli** (omat ohitukset, kolari vs. puhdas: 70 / 567): AUC 0,70, logloss 0,324 vs. perustaso 0,346.
  AI:n 354 aloituksessa ei ole yhtään vauriota, joten kolaririskiä ei voi oppia AI:n omasta ajosta.
- **Asiakkaan lähtö/odotus -malli** (`w_pass`-hetket, joissa suunnitelma; 7 350 riviä, 1 128 odotusta, 48 lokia):
  samalla väärien lähtöjen osuudella (19 %) sääntö löytää 35 % asiakkaan lähdöistä, logistinen 54 %, MLP (8) 58 %.
  **Mutta perässä ajettaessa (|dv| < 6 m/s, väli < 4 s; 487 riviä, 103 odotusta)** AUC on 0,58 / 0,52 eli lähes
  arvaus, eikä vastaantulijan marginaali saa painoa. AI tekee päätöksensä juuri siellä. Mallia ei kytketä.
  `dv` syötteenä olisi vuoto: malli oppisi "lähde, kun vauhtia on", ja perässä ajava AI jäisi odottamaan.
- **Todellinen ero:** asiakkaan nopeusero ohitukseen lähtiessä on mediaani +20,6 m/s, AI:n +1,5 m/s (63 % AI:n
  aloituksista alle 3 m/s). AI vie loppuun 41 % aloituksista (dv > 10 m/s: 22 %).
- **Seuraavaksi:** q93 (keskeytyvät ohitukset), sitten vauhdilla ohitukseen tulo. Malli uudelleen, kun AI:n
  aloituksista valtaosa valmistuu ja perässä ajetun varjodatan odotuksia on selvästi enemmän kuin 103.

## 11. Ohituksen arvomalli 2026-12-07 (q96): rakennettu, opetetaan vasta 0.4.21:n lokeilla

`brain/learn/` (puhdas Python) + `common/fearless/passnet.lua` (varjo). Sopimus: `docs/briefs/q96_pass_model.md`.

- **Malli arvioi lopputuloksen, ei kopioi kuljettajaa.** Neljä ennustetta: kolari, läheltä piti, ohitus valmis, ja kuinka
  kauan hitaamman takana vielä ollaan, jos odotetaan. Lähde, jos `30·kolari + 5·läheltä + (1 − valmis)·(3 + W) < W`,
  `W = 0,5 · odotus`. Kolari- ja läheltä piti -ennusteessa pidempi näkyvyys ei voi lisätä riskiä.
- **Odotus päättyy vasta, kun auto on ohitettu tai poissa.** Ensimmäinen versio laski sen seuraavaan aloitukseen ja
  jäi lähes aina odottamaan (AI:n 405 aloituksesta 20 "lähde").
- **Savutesti vanhoilla lokeilla (ei tallennettu):** "lähde" 238 aloitusta, valmiita 53 %; "odota" 168, valmiita 27 %.
  Kolari AUC 0,77, valmis 0,67; odotusaika ei vielä ennustu tilanteesta (vakio). Asiakkaan puhtaista 267 / 465 "lähde".
- **Kolarit telemetriasta:** `dec_out.dmg` jää usein nollaksi, joten kolari = telemetrian vauriohyppy > 500 ohituksen
  alusta 2 s sen loppuun (`hit`). Datatilan korjaus kolarin jälkeen pudotti kolariohituksen datasta; nyt se säilyy.
- **`prep`-rivit eivät ole odotusta:** säännöt ovat silloin jo lähdössä, ja lyhyt odotus tekisi mallista aran.
- **Ajo:** `python3 -m brain.dataset data/pc/logs --all`, sitten `python3 -m brain.learn data/learn/rows.jsonl
  [--hand-all] --export mod/fearless_driver/lua/common/fearless/passnet_weights.lua`. Oletuksena vain 0.4.21+.
  `--hand-all` ottaa kolariennusteeseen asiakkaan vanhat ohitukset: ne eivät riipu modin säännöistä.
- **Itsensä parantaminen:** malli → varjo → ohjaa pehmeää näkyvyysvaraa, datatila kokeilee rohkeampaa 20 %:ssa
  (`explore.k`) → uudet lopputulokset → uusi malli. Kovat rajat (sokea mutka, harja, kapea rako) pysyvät koodissa.
