# PROMPT PER AGENTE DI CODING — MONDO VOXEL VIVO

Copia tutto questo prompt all'agente di coding, insieme al `main.cpp` aggiornato.

---

Sei un agente di coding senior specializzato in C++, raylib, generazione procedurale e rendering voxel.

Devi modificare il progetto esistente `main.cpp`: un gioco isometrico third-person in C++/raylib, ispirato a Minecraft Dungeons, con terreno procedurale voxel, percorso, zone verdi percorribili, montagne gialle come barriera, void, nebbia matematica e picchi rocciosi nel void.

Il tuo compito è dare vita al mondo aggiungendo vegetazione, rocce, cristalli, strutture, landmark, luci finte, particelle ed effetti ambientali.

Ogni elemento visibile del mondo deve essere costruito voxel per voxel con cubi. Non usare modelli 3D esterni, texture fotografiche, sprite, billboard, immagini generate, alberi fatti con piani incrociati o decorazioni prese da asset pack.

Non riscrivere il gioco da zero. Non sostituire il generatore del terreno con un altro sistema. Non fare refactoring non richiesti. Lavora sul codice esistente, in fasi ordinate, compilando e verificando dopo ogni fase.

## 1. Riferimento visivo da raggiungere

Le immagini di riferimento mostrano tre atmosfere dello stesso gioco voxel isometrico:

1. **Crystal Mines**
   - Caverna/miniera scura in pietra viola, grigia e marrone.
   - Cristalli cian e viola luminosi, costruiti con voxel.
   - Lava arancione in profondità, con luce calda sulle rocce.
   - Portale viola, lanterne, casse, binari, carrello, strutture in legno e metallo.
   - Atmosfera cupa, ma percorso e personaggi sempre leggibili.
   - Bagliori colorati localizzati, non illuminazione uniforme.

2. **Villaggio e Lost Herbs**
   - Mondo verde luminoso e accogliente.
   - Sentiero in terra/pietra chiaro e leggibile.
   - Casa voxel con tetto rosso, camino e fumo.
   - Alberi grandi con chiome dense, albero rosa, cespugli, fiori, erba, coltivazioni, recinti, bancarella, ponte, fiume e cascata.
   - Elementi di vita quotidiana: casse, barili, cartelli, lanterne, animali semplici e NPC.
   - Il verde non è piatto: variazioni di tono, ombre alla base, vegetazione a più altezze.

3. **Ancient Portal / Floating Ruins**
   - Rovine in pietra su isole sospese sopra un void viola.
   - Portale viola luminoso, lanterne calde, bancarella, stendardo, altare/cristallo azzurro.
   - Vegetazione tra le pietre, fiori, muschio, rampicanti e rocce spezzate.
   - Nebbia viola nel void, isole e rocce che emergono dalla nebbia.
   - Contrasto forte tra luce calda delle lanterne e luce fredda/viola del portale e dei cristalli.

Il risultato finale deve sembrare un diorama voxel curato: denso, leggibile, colorato, con profondità, atmosfera e punti di interesse. Non deve sembrare una mappa tecnica colorata in rosso, verde e giallo, né un insieme casuale di oggetti sparsi sul terreno.

## 2. Regole non negoziabili

### 2.1 Terreno e gameplay esistenti

Mantieni il significato attuale delle zone:

- **Rosso**: percorso principale e diramazioni. Deve occupare circa il **18-25% della terra giocabile**.
- **Verde**: terreno rialzato rispetto al rosso, dinamico, ondulato e percorribile senza pareti non scalabili.
- **Giallo**: montagna/barriera ripida. Il player deve fermarsi all'inizio del giallo, perché oltre c'è il void o una zona non percorribile.
- La mappa non deve avere grandi zone piatte.
- La mappa deve restare abbastanza stretta e leggibile, senza limiti artificiali troppo rigidi.
- Il percorso deve restare sempre percorribile dallo spawn.
- Le decorazioni non devono mai bloccare il percorso rosso, gli ingressi delle grotte, lo spawn o i passaggi stretti.

Puoi cambiare i colori finali delle zone per renderle materiali veri, ma devi conservare la logica:

- percorso rosso tecnico -> sentiero in terra, ghiaia o pietra;
- verde tecnico -> erba e vegetazione;
- giallo tecnico -> roccia, scogliera e montagna;
- arancione tecnico -> fianchi rocciosi, terra esposta o pietra calda.

Aggiungi un toggle debug, per esempio `F1`, per tornare ai colori tecnici rosso/verde/giallo/arancione e verificare le zone. Di default deve partire la vista artistica finale.

### 2.2 Nebbia matematica e picchi nel void

Mantieni, oppure implementa se mancano, questi elementi già decisi:

- Void scuro con **fog gradient totalmente matematico**, senza texture.
- Sfondo con gradiente verticale calcolato da formula, per esempio interpolazione esponenziale tra colore alto, orizzonte e colore basso.
- Alone radiale dietro l'isola, calcolato matematicamente.
- Nebbia con la distanza nello shader:
  - `distanceFog = 1.0 - exp(-pow(dist * fogDensity, 2.0))`
- Nebbia in altezza nello shader:
  - `heightFog = 1.0 / (1.0 + exp((worldY - fogTop) * fogHeightFalloff))`
- Veli lenti di nebbia generati con funzioni trigonometriche su X, Z e tempo. Niente rumore casuale per pixel.
- Isola giocabile sollevata sopra il livello principale della nebbia.
- Picchi rocciosi gialli/arancioni decorativi nel void:
  - base sotto la nebbia;
  - parte centrale sfumata dalla nebbia;
  - cima visibile sopra la nebbia;
  - forma irregolare ma continua, con creste radiali calcolate matematicamente;
  - alcuni picchi con satelliti più bassi;
  - nessun piccio deve coprire la terra giocabile;
  - i picchi non devono entrare in `heightMap`, non devono alterare collisioni, percorso o percentuali della terra;
  - i picchi devono essere voxel veri inseriti nelle mesh dei chunk, non coni, modelli o sprite.

Parametri da mantenere esposti e tarabili all'inizio del file o in una sezione config chiara:

- `VOID_PEAK_COUNT`
- `FOG_TOP_Y`
- `FOG_HEIGHT_FALLOFF`
- `FOG_DISTANCE_DENSITY`

Se lo shader non compila, il gioco deve usare il materiale default e continuare a funzionare. Non lasciare schermo nero.

### 2.3 Tutto voxel per voxel

Ogni elemento nuovo deve essere composto da cubi allineati alla griglia voxel esistente, salvo particelle VFX molto piccole che possono essere cubi dinamici non allineati alla griglia del terreno.

Sono vietati:

- modelli `.obj`, `.gltf`, `.fbx` o simili;
- texture esterne per fingere dettagli;
- sprite e billboard per alberi, erba, cristalli o strutture;
- piani trasparenti incrociati per vegetazione;
- sfere, cilindri, coni o capsule raylib come elementi finali del mondo;
- `DrawCube` chiamato per ogni voxel statico a ogni frame;
- decorazioni generate con `rand()` non deterministico;
- oggetti piazzati senza controllo di pendenza, percorso, collisioni e raggiungibilità.

Le decorazioni statiche devono entrare in `gridData` oppure in un sistema equivalente integrato nelle mesh dei chunk, con face culling. Le particelle dinamiche devono usare un pool limitato e riutilizzabile.

## 3. Architettura richiesta

Prima di scrivere codice, leggi tutto `main.cpp` e individua:

- generazione sagoma e percorso;
- `shapeMask`, `pathMask`, `valleyMask`, `pathDistance`;
- `heightMap`, `floatHeightMap`;
- `gridData`, `BlockId`, chunk e `buildChunkMesh`;
- grotte;
- movimento e collisioni del player;
- camera;
- shader della nebbia;
- picchi nel void;
- debug map/state.

Poi implementa in questo ordine. Non saltare fasi. Compila dopo ogni fase.

### Fase A — Palette materiali e variazione voxel

Estendi `BlockId` o introduci un sistema `MaterialId` equivalente, senza rompere collisioni e debug.

Materiali minimi:

- `PATH_DIRT`
- `PATH_STONE`
- `GRASS`
- `GRASS_DARK`
- `MOSS`
- `ROCK`
- `ROCK_DARK`
- `CLIFF`
- `WOOD`
- `WOOD_DARK`
- `LEAVES`
- `LEAVES_DARK`
- `LEAVES_PINK`
- `FLOWER_RED`
- `FLOWER_YELLOW`
- `FLOWER_WHITE`
- `CRYSTAL_CYAN`
- `CRYSTAL_PURPLE`
- `LAVA`
- `WATER`
- `LANTERN`
- `PORTAL`
- `ROOF_RED`
- `FABRIC_RED`
- `FABRIC_WHITE`
- `METAL_DARK`

Regole colore:

- Ogni materiale ha colore base, variazione deterministica per voxel e shading per faccia.
- La variazione deve usare hash deterministico di `x, y, z, seed`, non random per frame.
- Variazione piccola: il mondo deve sembrare curato, non confetti.
- Aggiungi scurimento alla base di alberi, rocce, muri e strutture per simulare ambient occlusion.
- Le facce superiori devono essere più luminose dei fianchi; il lato in ombra deve restare leggibile.
- Cristalli, lava, lanterne e portale devono avere materiale emissivo riconoscibile dallo shader o da una lista di sorgenti luminose.
- Mantieni il toggle debug con i colori tecnici originali.

### Fase B — Biomi e distribuzione coerente

Crea una mappa bioma deterministica, per esempio `biomeMap`, usando seed, rumore Perlin/fBM già presente, altezza, distanza dal percorso, grotte e posizione nella mappa.

Biomi minimi:

1. **Meadow / villaggio**
   - Erba chiara, fiori, alberi verdi e rosa, cespugli, recinti, coltivazioni, bancarelle, lanterne calde.
   - Più vicino allo spawn e alle zone basse/verdi.

2. **Forest / rovine**
   - Erba più scura, muschio, alberi fitti, rocce, pilastri rotti, archi, stendardi, lanterne, cristalli rari.
   - Zone verdi intermedie e bordi delle montagne.

3. **Crystal / mine**
   - Pietra scura, cristalli cian/viola, legno scuro, metallo, casse, binari, carrello, lava in profondità.
   - Grotte, zone alte, aree vicino al giallo o regioni specifiche della mappa.

4. **Portal / floating ruins**
   - Pietra viola/grigia, muschio, vegetazione tra le rovine, portale viola, altare azzurro, lanterne calde, nebbia più viola nel void vicino al landmark.
   - Un landmark principale, non portali sparsi ovunque.

Le transizioni tra biomi devono essere graduali. Non assegnare un bioma diverso a ogni cella in modo casuale.

### Fase C — Sistema di piazzamento decorazioni

Implementa un sistema deterministico di piazzamento con:

- RNG basato sul seed del mondo;
- griglia jitterata o Poisson-disc semplificato per evitare sovrapposizioni;
- controllo di `shapeMask`, `pathMask`, `pathDistance`, altezza, pendenza locale e bioma;
- mappa di occupazione `decorationOccupancy` per footprint solidi;
- distanza minima tra oggetti grandi;
- esclusione di spawn, centro del percorso, ingressi grotta e passaggi stretti;
- budget massimo per tipo di decorazione;
- conteggi finali stampati nel report di generazione o nel debug state.

Regole di piazzamento:

- Erba alta e fiori: soprattutto verde, anche vicino al bordo del percorso, mai al centro del rosso.
- Cespugli: verde e bordi del percorso, senza chiudere il passaggio.
- Alberi: verde con pendenza bassa/media, distanza sufficiente dal percorso; chioma può sporgere, tronco no.
- Rocce: verde, bordo giallo e zone rocciose; non sul centro del percorso.
- Cristalli: grotte, bioma crystal, base delle montagne e rovine; rari nel meadow.
- Lanterne: lungo il percorso ma fuori dal centro, vicino a landmark, ponti, grotte e incroci.
- Recinti e coltivazioni: solo vicino a villaggio/bancarella/casa, con orientamento coerente.
- Rovine: zone forest/ruins e portal, non distribuite uniformemente ovunque.
- Binari e carrello: solo bioma crystal/mine o ingresso grotta.
- Lava: profondità, chasms, grotte e void basso; mai sul percorso giocabile.
- Acqua: pozze, ruscelli o cascate decorative in zone basse/void; non allagare il percorso.

Ogni decorazione solida deve dichiarare:

- footprint in celle;
- altezza;
- se blocca il player;
- se può stare vicino al percorso;
- biomi ammessi;
- pendenza massima ammessa.

Dopo il piazzamento, esegui una validazione BFS dal punto di spawn:

- percorso rosso raggiungibile: deve restare **100%**;
- verde raggiungibile: deve restare almeno **95%**, salvo tasche già irraggiungibili prima delle decorazioni;
- nessuna decorazione solida sul centro del percorso;
- ingressi grotta non bloccati;
- se la validazione fallisce, rimuovi automaticamente le decorazioni responsabili o riduci la densità e ripeti.

### Fase D — Vegetazione voxel

Costruisci funzioni separate e leggibili, per esempio:

- `placeGrassTuft`
- `placeFlower`
- `placeBush`
- `placeOakTree`
- `placePineTree`
- `placePinkTree`
- `placeMushroomCluster`
- `placeVines`
- `placeCropPatch`

Requisiti visivi:

- Alberi con tronco voxel irregolare, rami e chioma a blob multipli, non una sfera perfetta e non un cubo unico.
- Chiome con almeno tre toni di verde o rosa, più scure sotto e più chiare sopra.
- Pini con livelli conici voxel e tronco visibile.
- Albero rosa raro, usato come punto di interesse.
- Cespugli con volume irregolare e piccoli fiori/bacche voxel.
- Erba alta composta da piccoli ciuffi voxel di altezze diverse.
- Fiori con stelo e testa colorata voxel.
- Rampicanti sui fianchi di scogliere e rovine, seguendo la superficie.
- Funghi luminosi rari in grotte e bioma crystal.

Scala indicativa rispetto alla griglia attuale:

- erba/fiori: 2-5 voxel di altezza;
- cespugli: 5-10 voxel;
- alberi normali: 34-58 voxel;
- alberi grandi landmark: fino a 70 voxel;
- chioma: raggio circa 11-22 voxel.

Adatta la scala se il player risulta troppo piccolo o troppo grande, ma mantieni proporzioni coerenti e leggibili dalla camera isometrica.

### Fase E — Rocce, cristalli e dettagli naturali

Implementa:

- massi voxel irregolari;
- gruppi di rocce piccole;
- stalagmiti in grotte;
- cristalli cian e viola con punte voxel sfalsate;
- cristalli grandi landmark;
- muschio su rocce e rovine;
- crepe di lava emissive in zone crystal/profonde;
- pozze d'acqua voxel con superficie animata tramite shader o variazione colore nel tempo;
- piccole cascate voxel dove esiste un dislivello adatto, senza modificare il percorso.

I cristalli devono sembrare costruiti a gradini voxel, con base più larga e punta più stretta. Non usare coni lisci.

### Fase F — Strutture e landmark

Implementa strutture voxel modulari, piazzate con orientamento coerente rispetto a percorso e terreno:

1. **Lantern post**
   - Palo in legno, braccio, lanterna emissiva, base in pietra.
   - Luce calda finta e flicker leggero.

2. **Signpost**
   - Palo e tavole voxel orientate verso incroci o landmark.

3. **Fence**
   - Pali e traverse voxel, tratti dritti o a L vicino a villaggio/coltivazioni.

4. **Crates and barrels**
   - Casse in legno con bordi più scuri; barili voxel approssimati a gradini, non cilindri.

5. **Market stall**
   - Banco, pali, tettoia a strisce rosse/bianche voxel, casse e piccoli oggetti colorati.

6. **Ruined pillars and arch**
   - Pilastri spezzati, capitelli, arco incompleto, muschio e rampicanti.

7. **Portal shrine**
   - Piattaforma in pietra, gradini, due pilastri, architrave, superficie portale viola emissiva voxel, cristalli e lanterne.
   - Particelle viola che salgono o orbitano lentamente.

8. **Crystal altar**
   - Base circolare a gradini voxel, cristallo azzurro centrale emissivo, piccole luci/particelle.

9. **Mine entrance / crystal mine props**
   - Travi in legno, binari voxel, carrello voxel, casse, cristalli, lanterne.
   - Solo vicino a grotte o bioma crystal.

10. **Small hut landmark**
    - Una sola casa o poche case vicino allo spawn/villaggio, non una città procedurale completa.
    - Muri voxel, tetto rosso a gradini, porta, finestre emissive, camino con fumo voxel/particelle.
    - Deve stare fuori dal percorso e non bloccare il passaggio.

Non implementare in questa fase quest, inventario, combattimento, dialoghi NPC, economia o UI completa. Se aggiungi NPC o animali, devono essere semplici voxel decorativi o quasi statici, senza sistemi di gameplay nuovi.

### Fase G — Luci finte, emissive e VFX

Implementa un sistema leggero e limitato:

- Lista di sorgenti luminose emissive: lanterne, cristalli, lava, portale, altare, finestre.
- Nello shader, usa al massimo **16 luci puntiformi finte** più vicine alla camera/player.
- Ogni luce ha posizione, colore, raggio, intensità e flicker deterministico.
- Lanterne: luce calda con flicker leggero.
- Cristalli: luce cian/viola stabile con pulsazione lenta.
- Lava: luce arancione pulsante.
- Portale: luce viola con pulsazione e particelle.
- Finestre: luce calda stabile.

VFX voxel/particelle con pool limitato:

- lucciole/spore nel meadow e nella foresta;
- foglie che cadono vicino agli alberi;
- polvere leggera sul percorso quando il player si muove, se semplice;
- fumo dal camino;
- scintille dai cristalli;
- particelle viola dal portale;
- braci sopra la lava;
- piccole gocce/schizzi vicino a cascate o acqua;
- alone emissivo finto con cubi trasparenti molto leggeri solo dove serve.

Limiti obbligatori:

- massimo **800 particelle dinamiche attive**;
- nessuna allocazione per frame nel sistema particelle;
- particelle fuori dalla distanza visiva non aggiornate o non disegnate;
- niente VFX che coprano player, percorso o nemici;
- VFX coerenti con bioma e ora/atmosfera.

Aggiungi ombre finte semplici:

- scurimento baked alla base delle decorazioni;
- blob shadow voxel/trasparente sotto player e oggetti grandi, se non crea artefatti;
- niente shadow mapping complesso in questa fase, salvo che sia già presente e stabile.

### Fase H — Camera, leggibilità e performance

Mantieni la camera isometrica third-person esistente.

Verifica che:

- player sempre leggibile;
- percorso sempre riconoscibile;
- alberi e strutture non nascondano il player in modo continuo;
- se una chioma copre il player, valuta trasparenza locale o riduzione densità vicino al percorso;
- fog e luci non lavano i colori del terreno giocabile;
- void, picchi e nebbia restano visibili ai bordi senza distrarre.

Performance obbligatorie:

- decorazioni statiche nelle mesh dei chunk;
- face culling anche per decorazioni;
- rebuild solo dei chunk dirty;
- frustum culling o distance culling dei chunk;
- nessun `DrawCube` per voxel statici;
- nessuna allocazione pesante per frame;
- generazione mondo con tempo misurato e riportato;
- obiettivo **60 FPS** sul PC Windows di riferimento;
- se la densità fa calare gli FPS, riduci prima erba/fiori/particelle, non percorso, montagne, fog o landmark principali.

Budget iniziali da rispettare o giustificare con misure:

- voxel decorativi statici: massimo circa **450.000**;
- particelle attive: massimo **800**;
- luci finte nello shader: massimo **16**;
- alberi grandi: densità controllata, non foresta uniforme su tutta la mappa;
- landmark principali: pochi e riconoscibili.

## 4. Parametri da esporre

Raggruppa i parametri principali in una sezione config chiara, per esempio:

- `DECORATION_DENSITY`
- `GRASS_DENSITY`
- `FLOWER_DENSITY`
- `TREE_DENSITY`
- `ROCK_DENSITY`
- `CRYSTAL_DENSITY`
- `LANTERN_SPACING`
- `MAX_STATIC_DECORATION_VOXELS`
- `MAX_PARTICLES`
- `MAX_FAKE_LIGHTS`
- `ENABLE_VFX`
- `ENABLE_DEBUG_ZONE_COLORS`
- `VOID_PEAK_COUNT`
- `FOG_TOP_Y`
- `FOG_HEIGHT_FALLOFF`
- `FOG_DISTANCE_DENSITY`

Non nascondere numeri magici importanti dentro le funzioni senza commento.

## 5. Ordine di lavoro obbligatorio

Procedi così:

1. Leggi il codice esistente e riassumi in poche righe cosa hai capito.
2. Compila la versione attuale prima di modificarla.
3. Implementa palette materiali e toggle debug.
4. Compila e verifica screenshot o descrizione visiva.
5. Implementa biomi e sistema di piazzamento con validazione BFS.
6. Aggiungi vegetazione.
7. Aggiungi rocce e cristalli.
8. Aggiungi strutture e landmark.
9. Aggiungi luci finte e VFX.
10. Verifica fog, void e picchi.
11. Ottimizza performance se necessario.
12. Esegui test finali su più seed.

Non fare tutto in un unico blocco enorme senza compilazioni intermedie. Se una fase rompe il gioco, correggila prima di passare alla successiva.

## 6. Test e criteri di accettazione

Alla fine devi riportare prove concrete, non solo dire "fatto".

Test minimi:

- compilazione con raylib reale su Windows;
- avvio del gioco senza crash;
- almeno **5 seed** generati;
- per ogni seed:
  - percentuale rosso;
  - percentuale verde;
  - percentuale giallo;
  - rosso raggiungibile;
  - verde raggiungibile;
  - numero alberi;
  - numero cespugli;
  - numero cristalli;
  - numero lanterne;
  - numero landmark;
  - voxel decorativi statici;
  - tempo di generazione;
  - FPS approssimativi in gioco;
- verifica che nessuna decorazione blocchi il percorso;
- verifica che il player si fermi al giallo;
- verifica che fog e picchi nel void siano visibili;
- verifica toggle debug colori tecnici;
- screenshot o, se non puoi fare screenshot, descrizione precisa di cosa hai verificato a runtime.

Scene da controllare visivamente:

1. spawn/villaggio;
2. percorso nel meadow;
3. foresta/rovine;
4. base di una montagna gialla;
5. bordo mappa con void, fog e picchi;
6. grotta o bioma crystal;
7. portale/altare;
8. vista debug rosso/verde/giallo.

Criteri di accettazione:

- rosso tra **18% e 25%** della terra;
- rosso raggiungibile **100%**;
- verde raggiungibile almeno **95%**;
- giallo presente come montagna/barriera significativa;
- niente grandi zone piatte nuove;
- mondo visibilmente vivo in tutti i biomi;
- vegetazione, strutture e cristalli chiaramente voxel;
- fog gradient matematico presente;
- picchi gialli nel void che emergono dalla nebbia;
- performance accettabile e misurata;
- nessun asset esterno aggiunto.

## 7. Cosa non devi fare

- Non riscrivere il generatore del terreno senza motivo.
- Non cambiare significato di rosso, verde e giallo.
- Non rendere il giallo percorribile.
- Non allargare il percorso oltre il 25% della terra.
- Non riempire tutta la mappa con la stessa densità di oggetti.
- Non mettere alberi, rocce o strutture al centro del percorso.
- Non usare asset, texture, sprite o modelli esterni.
- Non aggiungere combattimento, quest, inventario, dialoghi o UI completa in questa fase.
- Non dichiarare completato ciò che non hai compilato e provato.
- Non nascondere errori di shader, cali FPS o problemi di raggiungibilità.

## 8. Report finale richiesto

Nel report finale includi:

- file modificati;
- fasi completate;
- nuovi materiali e decorazioni;
- come funziona il piazzamento;
- come funzionano fog, picchi nel void, luci e VFX;
- parametri principali da tarare;
- risultati dei 5 seed;
- FPS e tempo di generazione;
- screenshot o prove runtime;
- limiti noti e prossimi passi consigliati.

Se qualcosa non è stato possibile, dillo chiaramente e spiega il blocco tecnico. Non inventare risultati.
