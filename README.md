# VoxelDungeon

Generatore procedurale di un mondo voxel in C++ con raylib. Crea un mondo con biomi, strutture, decorazioni (vegetazione, rocce, cristalli, landmark), luci finte e effetti particellari.

## Requisiti

- Windows (build MinGW).
- raylib 6.2 (inclusa in `raylib-6.2_win64_mingw-w64/`).
- `mingw32-make` e `g++`.

## Compilazione

```bash
mingw32-make            # produce main.exe
mingw32-make TARGET=main_check.exe   # build di controllo
```

## Esecuzione

```bash
./main.exe              # avvia il mondo con interfaccia grafica
./main.exe --bench 5    # benchmark su 5 seed, scrive world_report.txt
```

## Controlli

- `F1`: alterna colori tecnici / vista artistica.
- Movimento: tasti WASD + mouse (come nel codice).

## Caratteristiche

- Biomi: prato, foresta, cristalli, portale.
- Decorazioni: alberi, fiori, erba, funghi, rocce, cristalli, viti, orti.
- Strutture e landmark: casa, bancarella, recinto, portale.
- Luci finte (max 16 nello shader) con attenuazione cubica.
- Particelle 2D (max 800): lucciole, foglie, polvere, fumo, scintille, portale, braci, schizzi.
- Validazione BFS: gradino max 2, picchi vietati; rosso 18-25% del terreno, verde >=95% calpestabile.

## Report

Il file `world_report.txt` contiene i risultati del benchmark sui 5 seed (tempi, percentuali rosso/verde, voxel decorativi, blocchi rimossi).

## Licenza

Vedi `raylib-6.2_win64_mingw-w64/LICENSE` per raylib.
EOF