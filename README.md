# VoxelDungeon

Action RPG voxel isometrico in C++ con raylib, stile Minecraft Dungeons: mondo superficie verde con villaggio vivo organico, 5 tipi di dungeon randomici (sotterraneo, forestale, montano, castello nel void, Tempo), 4 personaggi giocabili, scheletri con varianti per dungeon, boss enormi ancestrali, 30 set equipaggiamento da 7 pezzi (210 prop) con bonus 2/4/7, ordini di raccolta ai compagni e particelle dense.

## Progressione

- Ogni tipo dungeon ha un livello: completandolo sale, con mappa, nemici e loot migliori.
- Ogni 5 livelli un Piano Maestro: boss, party completo con switch personaggio, set completo garantito.
- 25 boss: 5 categorie x 5 Piani Maestri.
- Morte in dungeon: perdi il loot del run.
- Villaggio hub: fabbro, incantatore, mercante, cucina, bacheca missioni. Cresce in tempo reale simulato a ogni dungeon; il livello villaggio e' definito dal Piano Maestro raggiunto.

## Requisiti e compilazione (Windows)

- raylib 6.2 inclusa in `raylib-6.2_win64_mingw-w64/`, `mingw32-make` e `g++`.

```bash
mingw32-make            # produce main.exe
./main.exe              # avvia il gioco
./main.exe --bench 5    # benchmark su 5 seed, scrive world_report.txt
```

## Controlli

Controller Xbox consigliato:

- Stick sinistro: movimento. Stick destro: camera.
- X: attacco. Y / RT: abilita'. B / LT: roll. A: interagisci.
- LB/RB: switch personaggio (Piani Maestri) / schede menu.
- D-pad: menu e pozione. Start: pausa/settings. Back: inventario/set.

Tastiera: WASD movimento, F interagisci, H pozione, V servizi villaggio, Tab inventario, P pausa, F2 ora, F3 meteo, F4 stagione.

## Note

- Grafica AAA senza biomi superficie: giorno/notte, meteo, stagioni, vento globale, fiume, isole fluttuanti, cielo void, lente di occlusione circolare.
- Personaggi, boss e gear sono procedurali micro-voxel: catalogo demo da rivedere per la versione finale.
- Salvataggio locale con checksum e backup.

## Licenza

Vedi `raylib-6.2_win64_mingw-w64/LICENSE` per raylib.
