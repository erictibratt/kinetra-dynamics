# Gratis referensljud för akustisk realism

Datum: 2026-12-18

Listan sammanställer fritt nedladdningsbara inspelningar som kan användas som referens för ljudarbetet (P0-2, P0-3, P1-1, P1-2, P1-3, P2-1, P3-1). Inga ljudfiler ska checkas in i git; spara dem externt eller i en ignorerad referensmapp (t.ex. `captures/reference-audio/`) tillsammans med `SOURCES.md`/checksummor. Kontrollera alltid licensen på sidan vid nedladdning; CC BY kräver attribution, CC0 kräver ingen men attribution uppskattas.

## Rekommenderad startordning

| Prio | Vad | Källa / licens | Format | Varför |
|---:|---|---|---|---|
| 1 | **Audi R8 idle, revs, backfire** av Jonas_Jocys | [Freesound 457733](https://freesound.org/people/Jonas_Jocys/sounds/457733) · CC BY 4.0 | 48 kHz / 24-bit stereo WAV, 2:08, 35,3 MB | Riktig Audi R8, dokumenterad mikrofonuppställning (Sennheiser MKH-416 ovanifrån + SE Electronics wide cardioid bakom bilen), tomgång/varvning/backfire → P0-2/P0-3/P1-2/P1-3. Kommentarer nämner clipping/close-mic-distortion; bra för transienter/timbre, inte absolut linearitetsreferens. |
| 2 | **Porsche 911 boxer revving** av jerry.berumen | [Freesound 772802](https://freesound.org/people/jerry.berumen/sounds/772802) · CC BY 4.0 | 96 kHz / 24-bit mono WAV, 0:53, 14,5 MB | Boxer6-referens i hög upplösning, Sony PCM-A10. Passar boxer6-presetets karaktär och P1-1/P1-2. |
| 3 | **2002 Honda F20C** av Tyler Riddle | [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:2002-Honda-F20C.ogg) · CC BY 3.0 | Ogg Vorbis (48 kHz/24-bit inspelning i motorrum, Audio-Technica P735 → M-Audio FastTrack) | Dokumenterad inline4 NA-inspelning i motorrum; bra inline4/layout- och P1-1-referens. Lossy Ogg, inte WAV. |
| 4 | **Lexus IS300 (2JZ-GE)** | [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Lexus_IS300_-_engine_and_exhaust_sound_(YouTube_686ZpNvX1sY).opus) · CC BY 3.0 | Ogg Opus, lossy (YouTube CC-BY-källa) | Inline6 NA start/varv/acceleration som layoutreferens. Komplettera gärna med en WAV-inspelning om du hittar. |
| 5 | **Audi R8 4.2 med Ragazzon-avgassystem** | [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Audi_R8_42_with_Ragazzon_exhaust_-_engine_and_exhaust_sound_(YouTube_W8Ii1a8dSNw).opus) · CC BY 3.0 | Ogg Opus, 37 s, 403 KB, lossy | R8 4.2 V8 nära standardmotorn (eftermarknadsavgassystem), start/varv/acceleration. Bra A/B-referens för V8 4.2, men lossy och okänd mikrofongeometri. |
| 6 | **Audi V8 Acceleration Sound** av FFKoenigsegg20012017 | [Freesound 339703](https://freesound.org/people/FFKoenigsegg20012017/sounds/339703) · CC0 | 44,1 kHz / 16-bit mono WAV, 0:13,6, 1,1 MB | Riktig Audi V8 under acceleration (väg, hög hastighet/Doppler, vägbrus); användbar för övergripande V8-spektrum men inte steady-state/mikrofonkalibrering. |
| 7 | **Subaru WRX Exhaust Sounds** av ulose2piranha | [Freesound 273334](https://freesound.org/people/ulose2piranha/sounds/273334) · CC0 | 44,1 kHz / 16-bit stereo WAV, 0:35, 6,0 MB | 2003 Subaru Impreza WRX boxer4 med 3" turbo-back; tomgång + flera varvningar. Turbo/mufflad enligt uppladdaren; boxer-referens. |
| 8 | **AC Cobra Engine** (Ford 427 V8) | [BigSoundBank 0534](https://bigsoundbank.com/ac-cobra-engine-s0534.html) · CC0 | WAV 48 kHz / 16-bit mono, 0:26, 2,4 MB (även MP3/OGG) | Start + stopp av stor V8 utomhus; mycket användbar för P0-3 start/stopp-gate. Ingen registrering krävs. |
| 9 | **BMW 120d start/idle/stop** (diesel inline4) | [Outside start](https://freesound.org/people/GiocoSound/sounds/401558), [outside stop](https://freesound.org/people/GiocoSound/sounds/401557), [outside idle](https://freesound.org/people/GiocoSound/sounds/401552) · CC0 | 48 kHz / 24-bit WAV | Kontrollerade start/stopp/tomgångsinspelningar med dokumenterade mikrofoner (Earthworks QTC30/Rode NT4). Diesel ska inte användas för bensintimbre, men är bra för start-/stopphöljeslogik i P0-3. |
| 10 | **Car Engine Sounds-samlingen** (442 filer) | [Internet Archive `car-engines`](https://archive.org/details/car-engines) · CC0 | Original VBR MP3 + Ogg-derivat, enstaka filer | Bred gratis CC0-samling: `8 Audi S5 Coupe Quattro` (4.2 V8-släkting), `11 Audi v10`, `18 Porsche 911 GT3`, `19 Porsche 997 GT3 RS`, `26 Porsche Cayman S`, `21 Subaru Impreza WRX`, `honda s2000`, `7 Chevrolet Corvette C6`, `10 Ford Mustang` m.fl. Lossy och till stor del väg-/körinspelningar med okänd mikrofongeometri – bra för grov ordnings-/timbrejämförelse, inte exakt kalibrering. |

## Wikimedia Commons – direkta originalfiler (CC BY 3.0, lossy Ogg)

Dessa kan laddas ner direkt utan konto från Commons; behåll sidlänk + författare för attribution:

- Audi R8 4.2 Ragazzon: https://upload.wikimedia.org/wikipedia/commons/b/b8/Audi_R8_42_with_Ragazzon_exhaust_-_engine_and_exhaust_sound_%28YouTube_W8Ii1a8dSNw%29.opus
- Porsche 911 GT3 RS (991), Automotion Media, 150 s: https://upload.wikimedia.org/wikipedia/commons/9/9e/Porsche_911_GT3_RS_%28991%29_-_engine_and_exhaust_sound_%28YouTube_otznJ2rBoks%29.opus
- Porsche 718 Cayman GT4 (4.0 boxer6), Automotion Media, 101 s: https://upload.wikimedia.org/wikipedia/commons/3/3d/Porsche_718_Cayman_GT4_-_engine_and_exhaust_sound_%28YouTube_kkIs6pcgVBo%29.opus
- Honda S2000, Y Racing, 131 s: https://upload.wikimedia.org/wikipedia/commons/b/bb/Honda_S2000_-_engine_and_exhaust_sound_%28YouTube_aTd8viYxxnU%29.opus
- 2002 Honda F20C, Tyler Riddle: https://upload.wikimedia.org/wikipedia/commons/0/0d/2002-Honda-F20C.ogg

Övriga Commons-filer med CC BY 3.0 som kan vara användbara: `BMW M Coupé`, `Porsche 911 GT3 (997)`, `Subaru WRX STI`, `Ford Mustang GT (S550)`, `Chevrolet Corvette C6 Z06`, `BMW M5 E60`.

## Freesound – ytterligare användbara CC0/CC BY-filer

Freesound kräver gratis konto för original-WAV/AIFF-nedladdning. Kontrollera licensen på varje sida:

- `M3 accelerate` av ccdff2: [343369](https://freesound.org/people/ccdff2/sounds/343369) · CC BY 3.0 · AIFF 44,1 kHz / 24-bit stereo, 21 s · BMW M3 acceleration (generation ej angiven i listningen).
- `Car engine` av XiiiSamples: [384107](https://freesound.org/people/XiiiSamples/sounds/384107) · CC0 · WAV 96 kHz / 24-bit stereo, 29 s · Zoom H1; bilmodell ej angiven, bra högupplöst tomgång.
- `FR- Car engine, start, revs lots.wav` av Dan_AudioFile: [592410](https://freesound.org/people/Dan_AudioFile/sounds/592410) · CC BY 4.0 · WAV 44,1 kHz / 24-bit stereo, 1:16 · start/varv/stopp, bilmodell ej angiven.
- `Ignition Starting and Engine Rev on a Vintage Race Car` av timothyd4y: [472610](https://freesound.org/people/timothyd4y/sounds/472610) · CC0 · WAV 48 kHz / 24-bit stereo, 36 s.
- `porsche_911.wav` av mharo: [55727](https://freesound.org/people/mharo/sounds/55727) · CC0 · luftkyld boxer6, kontrollera format på sidan.
- `Import car revs on Chassis Dyno with Turbo.wav` av editboy23: [496171](https://freesound.org/people/editboy23/sounds/496171) · CC0 · dyno-rev med turbo.

Undvik CC BY-NC (t.ex. FritzSounds Porsche GT3 Cup) om filerna ska kunna användas utan non-commercial-begränsning; de kan duga för intern icke-kommersiell analys men inte som projektets fria referens.

## Vad gratislistan täcker – och inte täcker

**Täcker bra:** start/stopp/varvning/backfire/limiter-liknande transienter, övergripande timbre och ordningsstruktur per motorlayout (V8, inline6, boxer6, boxer4, inline4), vissa dokumenterade mikrofonuppställningar (Audi R8 Jonas_Jocys, BMW 120d GiocoSound, Honda F20C i motorrum).

**Täcker inte:** kalibrerad flervinklad direktivitetsmätning, in-duct tryck/temperatur/flöde, synkron RPM/moment/CAN-logg, absolut ljudnivå/kalibrerad mikrofonkänslighet, stock-R8 med känd originalavgassystem och okända mikrofonavstånd/vinklar (särskilt YouTube-klippen). Dessa kräver antingen egen mätning enligt P3-1 eller acceptans av att P1-2/P1-3 initialt kalibreras mot analytiska modeller + dessa öppna referenser med dokumenterad osäkerhet.

## Praktiskt vid nedladdning

1. Spara råfilerna oförändrade i `captures/reference-audio/<källa>/` (ignored) eller utanför repot; konvertera/trimma inte originalen.
2. Skriv en `SOURCES.md` med: filnamn, URL, författare, licens + licens-URL, nedladdningsdatum, SHA-256, motor/bil, inspelningsförhållanden, eventuella kända brister (clipping, lossy, vägbrus).
3. För Freesound: ladda ner originalfilen (WAV/AIFF), inte MP3-preview. För Wikimedia: original `.opus`/`.ogg`, inte transkodad MP3. För Internet Archive: original-MP3 eller Ogg-derivat, notera att det är lossy.
4. Attribution: spara författare + Commons/Freesound-länk + licens. Ingen tredjepartsfil checkas in i git.
