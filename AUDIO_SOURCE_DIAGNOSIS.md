# Motorljud – spårning av pulsform och numerisk bandbredd

## Resultat

Diagnosen följer upp användarens bedömning att standardljudet är bättre än
volymmonopolkandidaten. Båda ljuden är mycket periodiska. Kandidaten saknar
dessutom en stor del av den struktur som standardens syntetiska jitter,
derivata och modal-IR tillför. Mätningarna nedan identifierar tre oberoende
orsaker: förlust av bandbredd i gasnätet, koherent summering av avgasbankerna
och mycket liten variation mellan verkliga simulerade ventilpulser. Mastering
förstärker tondominansen ytterligare. Ingen ny ljudpreset har valts.

Arbetet är mätbaserat. Direkt hörselbedömning kunde inte utföras i denna session.
Referens-R8:ans motorvariant, RPM, avgassystem och mikrofongeometri är okända.
Dess tidigare uppmätta värden är relativa jämförelser och ingen kalibrerad
modell av exakt samma driftfall.

## 1. Numerisk vågutbredning

Ny diagnostik i `kinetra_tests --acoustic-bandwidth` använder produktionskoden
för Pipe (HLLC, begränsad linjär rekonstruktion, tvåstegs tidsintegration,
CFL 0,44). Den propagerar en liten högergående sinusvåg (0,5 Pa) i ett
periodiskt 1,6 m långt rör. Konstant c = 480 m/s, p = 101325 Pa, stillastående
gas och konstant tvärsnitt utan friktion eller värmeöverföring. Efter exakt
en genomlöpning ska varje heltalsmod återvända med ursprunglig fas och
amplitud. Fourierprojektion mäter amplitudförlust och fasfel. Alla 32 fall
fullföljdes utan instabilitet eller fallback. Testet kontrollerar också att
den finaste 300 Hz-vågen behåller minst 99,5 % amplitud och fasfel <0,1°.

| Frekvens | 20 mm | 10 mm | 5 mm | 2,5 mm |
|---:|---:|---:|---:|---:|
| 300 Hz | −0,006 dB | −0,001 dB | ≈0 dB | ≈0 dB |
| 600 Hz | −0,13 | −0,013 | −0,001 | ≈0 |
| 1200 Hz | −2,56 | −0,30 | −0,033 | −0,003 |
| 2400 Hz | −32,14 | −5,48 | −0,74 | −0,08 |
| 3600 Hz | −92,69 | −25,06 | −3,69 | −0,51 |
| 4800 Hz | under numeriskt användbar nivå | −65,78 | −11,31 | −1,69 |

Med preliminärt krav ≤1 dB amplitudförlust och ≤10° fasfel uppfyller
20 mm de testade frekvenserna till och med 600 Hz, 10 mm till 1200 Hz,
5 mm till 2400 Hz och 2,5 mm till 3600 Hz. Exempelvis 2400 Hz vid 20 mm
ger 43° fasfel, vid 5 mm 3,56°. För mycket svaga återstående moder kan
avrundningsfel/diskreta harmoniska moder påverka mätvärdet, och fasen
är definierad modulo 360°. Detta är ett idealiserat prov med en vald
ljudhastighet och gångsträcka. En faktisk motor har varierande temperatur,
medelflöde, reflektioner, grenar och diskontinuiteter. Resultatet visar
att hela audiofrekvensområdet inte kan antas vara tillförlitligt i CFD:n
bara för att ljud exporteras i 48 kHz.

## 2. Följ signalen i motorn

V8, 20 mm standardmesh, 3 CPU-arbetare, konstant gasmodell. Varm tomgång
5–6 s (medel 856,68 RPM), 4000-hållning 2,5–3,5 s (4000,36 RPM, begärd
pedal 0,55). Utökad `--acoustic-trace` läser accepterade massflöden vid
primärrörens utgångar och slutrörens inlopp samt collectortryck. Den
lägger också till vevaxelvinkel och befintligt runnertryck per cylinder.
CFD använder samma konservativa flöden som tidigare. Tryck vid utloppscellen
och dess densitet i den gamla diagnostiken hämtas precis före tidssteget,
medan collector- och runnertryck samt vinkel är accepterade sluttillstånd.
Gränsfluxerna är stegets RK-medelvärden. Tidsförskjutningen på högst ett
CFD-steg måste beaktas vid detaljerad fasidentifiering.

Welch (48 kHz, Hann 0,25 s, 50 % överlapp), kanalmedelvärde av effektspektra.
Volym- och massflöden utgår från samma accepterade outletflux; Q = massflöde /
lokal densitet. Per-cylinder ventil- och runnerflux summeras separat för
respektive bank. Följande tabell jämför AC RMS inom samma band och samma
enhet (kg/s) med summan av ventilflöden i respektive bank. Den beskriver
den resulterande signalen i motorn, inklusive fysisk dämpning, reflektion,
interferens och numeriska förluster.

| Led | Tomgång 1–4 kHz | Tomgång 4–8 kHz | 4000 RPM 1–4 kHz | 4000 RPM 4–8 kHz |
|---|---:|---:|---:|---:|
| Avgasventiler, banksumma | 0 dB | 0 dB | 0 dB | 0 dB |
| Primärrörens utgångar, banksumma | −26,73 | −47,88 | −1,85 | −42,22 |
| Slutrörens inlopp efter collector | −45,03 | −51,77 | −22,61 | −59,53 |
| Slutrörens utlopp | −38,41 | −56,03 | −4,20 | −49,13 |

Ventilflödet är redan pulsrikt (crest >13 dB för enskilda cylindrar,
1–4 kHz ungefär −30 dB av egen AC-energi vid tomgång). Banksummering vid
ventilerna ändrar nästan inte den relativa 1–4 kHz-energin. Det första
uppmätta stora innehållstappet ligger i primärrören. Collector och terminal
duct tillför ytterligare stark frekvensselektiv förändring. Slutröret kan
lokalt åter förstärka vissa band genom resonanser. Jämförelsen bevisar
ingen enskild linjär överföringsfunktion från ventil till utlopp.

### Mesh 20/10/5 mm

Samma driftfall, nominell meshändring i hela gasnätet. Bandenergi nedan i
dB relativt respektive utloppssignalstotala AC-energi. Värden för 20 mm
kommer från floatstems; verifierad matchning mot nya accepterade steg.

| Driftfall och signal | 20 mm 1–4 / 4–8 kHz | 10 mm | 5 mm |
|---|---:|---:|---:|
| Tomgång, massflöde | −66,53 / −88,90 | −65,09 / −87,78 | −64,01 / −86,56 |
| Tomgång, volymflöde | −65,43 / −86,75 | −63,84 / −85,22 | −62,69 / −84,00 |
| 4000, massflöde | −37,04 / −69,72 | −27,72 / −66,16 | −22,55 / −57,44 |
| 4000, volymflöde | −45,99 / −68,12 | −44,62 / −68,14 | −43,41 / −68,02 |

4000 RPM får 14,49 dB mer relativ 1–4 kHz-energi i massflödet vid 5 mm.
Volymflödet förändras mycket mindre. Densitetsdivisionen kan undertrycka
komponenter i massflödet, till exempel när en densitetsvariation passerar
utloppet utan en motsvarande hastighetsvariation. Massflöde och Q kan
därför inte betraktas som utbytbara akustiska källor. Validera tryck/partikel-
hastighet, akustisk impedans och strålning före val av källmodell.
Fasändringen för tändordningen (fjärde vevaxelordningen) i Q mellan 20
och 5 mm är ungefär 0,1° vid tomgång och 2,4° vid 4000. De övre banden
uppfyller inte 1 dB-konvergens och deras faser är fortfarande öppna.
5 mm har 1594 celler (standard 400) och uppmätt 0,17× realtid vid tomgång,
0,11× vid 4000 med trace/stems och delvis samtidig kompilering. Detta
är storleksordningsmått på kostnad. Inga omtag, first-order-fallbacks eller
klippta samples i 5 mm-fallen. Tätare mesh är kostsam och slutljudet blir
fortfarande nästan lika dominerat av en enda motorordning.

### Koherens, klang och mastering

Signalens vevaxelvinkel avvecklas och signalen samplas om till 4096 punkter
per komplett 720° arbetscykel. Energi i FFT-bin 8 motsvarar fjärde motorordningen
(tändfrekvensen för en jämntändande fyrtakts-V8). Kanalenergi summeras före
kvot för ordningsmåttet. Kolumnen 'banksumma' avser koherent medel av
de två bankkanalerna före lyssnarens direkta och reflekterade vägar.

| Led | Tomgång, energi i fjärde ordningen | 4000 RPM |
|---|---:|---:|
| Q per bank | 50,9 % | 5,6 % |
| Q, enkel banksumma | 97,2 % | 59,3 % |
| Q efter derivata, bankmedel av energier | 63,8 % | 25,7 % |
| Q efter derivata, koherent banksumma | 88,2 % | 78,9 % |
| Kandidat, lyssnarposition före mastering | 89,1 % | 79,1 % |
| Kandidat, slutmix | 96,5 % | 82,6 % |
| Kandidat 5 mm, slutmix | 96,5 % | 83,0 % |
| Standard, slutmix | 84,5 % | 6,1 % |

Det geometriskt symmetriska lyssnarläget och jämntändande bankernas
inbördes fas tar ut flera andra ordningar. Detta är en fysisk effekt
för en symmetrisk källa och lyssnare. En verklig installation har också
olika långa primärrör, komponentvariationer och annan mikrofonposition.
Mät bankerna individuellt och i flera lyssnarlägen innan någon ändring
av fas eller nivå görs. Vid 4000 domineras standarden i stället av cirka
432 Hz efter sin fasta procedur-IR (71,8 % inom ±12 Hz kring toppen).

Isolerade masteringkontroller på samma fysiska 20 mm-källa, hela slutmixen:

| Driftfall | Legacy AGC + notch | Legacy AGC utan notch | Fast gain 0,013 utan notch |
|---|---:|---:|---:|
| Tomgång, fjärde ordningen | 96,50 % | 96,48 % | 88,73 % |
| Tomgång, crest | 4,14 dB | 3,98 dB | 5,99 dB |
| 4000, fjärde ordningen | 82,57 % | 79,58 % | 77,77 % |
| 4000, crest | 7,09 dB | 6,24 dB | 6,84 dB |

AGC bidrar tydligt på tomgång. Notch är en sekundär effekt i dessa två
fall. Byte till fast gain har redan gett problem med nivåskillnad och
limiter enligt AUDIO_PHYSICAL_STEP6.md. Standardens jitter/air-modulation
ger pre-IR 4–8 kHz cirka −8 dB relativ energi i bägge driftfallen. Efter
lågpasset före samma bearbetning är bandet −86/−90 dB. Därför kommer mycket
av den hörbara detalj som finns i standarden från signalbearbetningen.
Kandidaten förlorar denna maskering, och dess fysiska källor behöver
verifieras innan standardens bearbetning kan ersättas.

### Förbrännings- och ventilvariation

Accepterade steg, enskild cylinder, fullständiga ventilöppning/stängning-
händelser i sista sekunden. Integrera signerat utgående massflöde endast
under ventilhändelsen; CV är standardavvikelse dividerad med medelvärde.
Mät cylindertryckets maximum mellan på varandra följande avgasöppningar
och trycket vid första positiva lyft. Intervall över de åtta cylindrarna:

| Mått | Tomgång (6–7 händelser/cylinder) | 4000 RPM (33–34) |
|---|---:|---:|
| Max cylindertryck CV | 1,04–2,06 % | 1,68–2,25 % |
| Tryck vid avgasöppning CV | 0,17–0,28 % | 0,30–0,40 % |
| Integrerad avgasmassa per händelse CV | 0,10–0,12 % | 0,009–0,014 % |
| Ventilflödets topp CV | 0,009–0,023 % | 0,16–0,18 % |

Befintlig ±3 % variation av brinntid påverkar topptrycket. Vid
avgasventilen har nästan hela variationen försvunnit. Denna lilla
pulsvariation är en separat möjlig rotorsak. Mät längre stationära
förlopp och verkligt COV_IMEP, tryck och luft/bränsleladdning före
kalibrering. Inga generella slumpvariationer i varvtal eller ljudpitch
behövs för att göra denna diagnos.

## 3. Utvecklingsbeslut

1. **Akustisk bandbredd.** För nästa isolerade experiment används ett
   separat linjärt akustiskt nät från avgasventilernas uppmätta flux,
   som parallell beräkning till CFD. Först en enda 0,34 m primär och
   1,24 m rörsektion; sedan collector med impedansviktad spridning,
   expansion, sidogren, termoviskös/komponentförlust och strålningslast.
   Jämför först med analytiska sinusfall och fin CFD vid små störningar.
   Kontrollera för varje fall både amplitud och fas, med målet ≤1 dB /
   ≤10° inom avsett band, samt resonansskifte med längd/temperatur
   och passivitet/avklingning. Inkludera medelflöde och lokalt c(T), och
   använd fysisk akustisk källimpedans eller dokumenterad approximativ
   ventilfluxkälla. Tidigare FFT-prototyp gav för mycket 1–4 kHz på
   tomgång, vilket gör fysisk komponentförlust och källimpedans viktiga.
   En preliminär fasjusterad övergång runt 500–800 Hz kan sedan provas
   mellan lågfrekvent CFD-strålning och en verifierad parallell överföring;
   dess frekvens måste följa uppmätt användbar bandbredd och får inte
   dubbelräkna det fysiska rörnätet. Detta är en utvecklingshypotes.
   Direkt 5 mm full CFD bevaras som referens för korta offlinefall.
2. **Banker och avgasradiering.** Mät enskild bank och symmetriskt plus
   asymmetriskt mikrofonläge, inklusive närfält och minst två avstånd.
   Exponera geometriskt härledda primärlängder per cylinder i separat
   testpreset. Verifiera fas/löptid och motorkonfiguration innan någon
   ändring i bankmix. Undersök också drag/flödesbrus, varm jet och
   omvandling från lokalt tryck/hastighet till ljudtryck. Kompakt
   volymmonopol gäller främst låga ka; för 71 mm mynning och c_air=343
   m/s är ka=1 omkring 1,54 kHz. Validera mynningens frekvensberoende
   direktivitet/impedans när den parallella modellen utökas.
3. **Förbränningsvariabilitet.** Logga 30 s per stationär driftpunkt
   och mät COV_IMEP, CA50, p vid avgasöppning och puls-energi. Prova
   separat fysikaliskt motiverad variation av förbränningsfas och
   effektiv frigjord energi, begränsad av faktiskt bränsle/syremassa.
   Kalibrera först mot lämpligt cylindertrycksunderlag. Kontrollera
   energibalans, medelvridmoment och determinism, även kallstart/limiter.
4. **Kompletterande källor och mastering.** Först när överföringen
   verifierats, mät flödesbrus från lokal hastighet/densitet, mekanisk
   excitation från tryckstigning och ventilslag samt fysisk
   insugsstrålning. Studera deras relativa nivå i kontrollerade
   inspelningar. Separata A/B för varje källa, därefter måttlig
   gainkorrektion med gemensam gain över tomgång/fullast/lyft/limiter.
   Jämför både orderenergi och icke-koherent innehåll. Godkännande
   baseras på lyssning och fysikmått, ingen specifik godtycklig
   energiprocent i en motorordning.

Bygg och utvärdera först punkt 1 och 2 i en separat opt-in ljudmodell.
Standardljudet är fortsatt det godkända lyssningsalternativet tills en
ny kandidat hörs som en förbättring.

## 4. Reproduktion och verifiering

Kör från repo-roten. CPU-bygget använde `scripts/build.ps1 -ToolchainRoot
'C:/Users/Eric Tibratt/Documents/ChatGPT/Fluid Sim 3D/.tools' -BuildDirectory
'build/physical-audio'`. Installerade binärer i out ändrades inte.

```powershell
$exe = 'build/physical-audio/kinetra_cli.exe'
$d = 'captures/audio-source-diagnosis'
$prev = 'captures/audio-physical-step6'
New-Item -ItemType Directory -Force $d | Out-Null
& build/physical-audio/kinetra_tests.exe configs/v8.json --acoustic-bandwidth |
    Set-Content -Encoding ascii "$d/pipe-bandwidth.csv"
$config = Get-Content configs/v8.json -Raw | ConvertFrom-Json
foreach ($mm in 5,10) {
    $config.cell_size_m = $mm / 1000
    $config | ConvertTo-Json -Depth 10 | Set-Content -Encoding ascii "$d/v8-mesh$mm.json"
}
$cases = @(@('warm-idle','--scenario','warm-idle','--seconds','6'),
           @('hold4000','--scenario','dyno-hold','--target-rpm','4000','--pedal','0.55','--seconds','3.5'))
$source = @('--source','volume-monopole','--exhaust-ir','dry','--exhaust-input-hz','4500')
foreach ($case in $cases) {
    $name = $case[0]
    $flags = $case[1..($case.Length-1)]
    $folder = "$d/path20/$name"
    New-Item -ItemType Directory -Force $folder | Out-Null
    & $exe --engine v8 @flags --threads 3 @source --wav-f32 --wav "$folder/final.wav" --trace "$folder/trace.csv" --acoustic-trace "$folder/acoustic.csv"
    if ($LASTEXITCODE -ne 0) { throw 'path trace failed' }
    foreach ($variant in 'standard','monopole4500','monopole4500-mesh10','mesh5') {
        $folder = "$prev/$variant/v8-$name"
        $engineFlags = @('--engine','v8')
        $audioFlags = $source
        if ($variant -eq 'standard') { $audioFlags = @() }
        if ($variant -eq 'monopole4500-mesh10') {
            $engineFlags = @('--config',"$d/v8-mesh10.json")
        }
        if ($variant -eq 'mesh5') {
            $folder = "$d/mesh5/$name"
            $engineFlags = @('--config',"$d/v8-mesh5.json")
        }
        New-Item -ItemType Directory -Force $folder | Out-Null
        & $exe @engineFlags @flags --threads 3 @audioFlags --wav-f32 --wav "$folder/final.wav" --trace "$folder/trace.csv" --stem-dir "$folder/stems"
        if ($LASTEXITCODE -ne 0) { throw 'audio capture failed' }
    }
    New-Item -ItemType Directory -Force "$d/mastering","$prev/monopole-fixed" | Out-Null
    & $exe --engine v8 @flags --threads 3 @source --notches none --wav-f32 --wav "$d/mastering/$name-no-notch.wav"
    if ($LASTEXITCODE -ne 0) { throw 'no-notch control failed' }
    & $exe --engine v8 @flags --threads 3 @source --mastering fixed --exhaust-gain 0.013 --notches none --wav-f32 --wav "$prev/monopole-fixed/v8-$name.wav"
    if ($LASTEXITCODE -ne 0) { throw 'fixed-gain control failed' }
}
python scripts/audio_source_diagnosis.py
```

I den faktiska körningen återanvändes floatstems och 20/10 mm-traces
från AUDIO_PHYSICAL_STEP6.md och 5 mm-fallen samt utökade traces och
notchkontroller renderades på nytt. Skriptet skriver metrics.json,
signal-metrics.csv och två korta nivåmatchade stereo-A/B/C-klipp till
captures/audio-source-diagnosis. Ordning i klippen är standard, fysisk
20 mm och fysisk 5 mm. Matchning sker i float före 16-bit-kvantisering
med deterministisk TPDF-dither.

Verifierat: CPU-build godkänd, nya 32-fallsprovet godkänt och
`kinetra_tests configs/v8.json --physical-audio` godkänt. Ny
acoustic-trace-körning av tomgång/4000 ger byte-identiskt float-WAV
och ordinarie trace mot tidigare 20 mm-kandidat. Standardens PCM16
varma tomgång är byte-identisk med audio-new-default-only
(SHA-256 8AF83634E27E04E49578BD209053912C9A657427A68B8E468862D86380AADA16).
Inga nya simulatorfysik- eller ljudalgoritmer i denna ändring.
Utökad diagnostik läser CPU-flux och accepterade CUDA-rapporter
via respektive befintliga gränssnitt; CUDA-build/test har inte körts.
Inga fullständiga CTest-matriser kördes för denna observerande ändring.
