// main.cpp
// Mondo voxel procedurale con raylib.
// Ogni avvio genera una mappa nuova partendo da un seed casuale basato sull'orologio.
// La mappa mantiene lo stesso stile di forma, ma cambia in modo procedurale.
// Il sentiero rosso ha piu' diramazioni: alcune finiscono in vicoli ciechi,
// altre scendono in una grotta scavata nella roccia.
// Regole del terreno: rosso = percorso, verde = spalla rialzata e percorribile,
// giallo = barriera ripida prima del void. La pendenza verde viene limitata
// esplicitamente, quindi la percorribilita' non dipende solo dal rumore.

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include <cmath>
#include <cstring>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstdarg>
#include <unordered_map>
#include <queue>
#include <tuple>
#include <string>
#include "debug_shared.h"

// ----------------------------------------------------------------------------
// Costanti del mondo
// ----------------------------------------------------------------------------
constexpr float CUBE_SIZE  = 0.017f;  // mondo un po' piu' stretto rispetto a player/camera
constexpr float PLAYER_CUBE_SIZE = 0.04f; // dimensione player indipendente dal voxel
constexpr int   CHUNK_SIZE = 32;      // celle per lato di un chunk (meno draw call, stessa griglia)
constexpr int   CHUNKS_X   = 65;      // chunk lungo X (2080 celle)
constexpr int   CHUNKS_Z   = 40;      // chunk lungo Z (1280 celle)
constexpr int   WORLD_X    = CHUNK_SIZE * CHUNKS_X;
constexpr int   WORLD_Y    = 192;     // altezza voxel raddoppiata (stesso mondo fisico)
constexpr int   WORLD_Z    = CHUNK_SIZE * CHUNKS_Z;
constexpr float HEIGHT_SCALE = 2.0f;  // scala verticale delle altezze in voxel

// Area della mappa originale: la sagoma di partenza resta ancorata qui
constexpr int   BASE_X     = 1280;
constexpr int   BASE_Z     = 1280;

constexpr int   MAX_REBUILD_PER_FRAME = 24; // limite mesh ricostruite per frame
constexpr float REBUILD_BUDGET_MS     = 10.0f; // budget tempo rebuild mesh per frame
constexpr float DRAW_DISTANCE         = 6.5f; // oltre: solo nebbia, chunk non disegnati

// Parametri principali del terreno. Sono raggruppati qui per poter tarare
// la mappa senza cercare numeri sparsi nella generazione.
constexpr float PATH_HALF_WIDTH          = 23.0f; // semilarghezza media sentiero principale
constexpr float BRANCH_PATH_HALF_WIDTH   = 16.0f; // diramazioni piu' strette del percorso principale
constexpr float PATH_FEATHER             = 12.0f; // transizione rosso/verde
constexpr float GREEN_SHOULDER_WIDTH     = 82.0f; // distanza su cui il verde sale dal rosso
constexpr float GREEN_MIN_RISE           = 1.8f;  // rialzo minimo del verde sul rosso (unita' altezza)
constexpr float GREEN_MAX_SLOPE_VOXELS   = 0.42f; // pendenza massima garantita nel verde, voxel/cella
constexpr float YELLOW_START_HEIGHT      = 18.0f; // da qui il profilo viene reso ripido (unita' altezza)
constexpr int   YELLOW_START_VOXELS      = 36;    // YELLOW_START_HEIGHT * HEIGHT_SCALE
constexpr float YELLOW_SLOPE_VOXELS      = 0.62f; // sopra questa pendenza la superficie diventa gialla
constexpr int   WORLD_Y_OFFSET           = 40;    // isola sospesa sopra il livello della nebbia
constexpr int   VOID_PEAK_COUNT          = 48;   // picchi rocciosi decorativi nel void
constexpr float FOG_TOP_Y                = 0.42f; // quota centrale della nebbia (unita' mondo)
constexpr float FOG_HEIGHT_FALLOFF       = 5.0f;  // transizione verticale ampia, niente tagli netti
constexpr float FOG_DISTANCE_DENSITY     = 0.035f;// nebbia esponenziale con la distanza

// ----------------------------------------------------------------------------
// Parametri di decorazioni, luci e VFX (sezione config, tutti tarabili qui)
// ----------------------------------------------------------------------------
constexpr float DECORATION_DENSITY    = 1.0f;   // densita' globale decorazioni (0..1)
constexpr float GRASS_DENSITY         = 0.38f;  // densita' ciuffi d'erba sul verde
constexpr float FLOWER_DENSITY        = 0.065f;  // densita' fiori sul verde
constexpr float TREE_DENSITY          = 1.0f;   // densita' alberi (0..1)
constexpr float ROCK_DENSITY          = 1.0f;   // densita' massi e rocce
constexpr float CRYSTAL_DENSITY       = 1.0f;   // densita' cristalli
constexpr float LANTERN_SPACING       = 52.0f;  // distanza (celle) tra lanterne sul percorso
constexpr int   MAX_STATIC_DECORATION_VOXELS = 485000; // budget voxel decorativi statici
constexpr int   SMALL_PROP_DIV        = 8;      // prop piccoli: micro-voxel 1/8 del terreno
constexpr int   SMALL_PROP_LOD_DIV    = 4;      // LOD lontano prop piccoli: 1/4
constexpr int   MAX_SMALL_PROP_INSTANCES = 6500; // budget istanze dettaglio contestuali
constexpr float SMALL_PROP_NEAR_DIST  = 1.38f;  // entro: mesh 1/8; oltre: LOD 1/4
constexpr float SMALL_PROP_DRAW_DIST  = 2.30f;  // culling chunk prop piccoli/scatter
constexpr int   MAX_PARTICLES         = 2400;    // particelle dinamiche attive massime
constexpr int   MAX_FAKE_LIGHTS       = 16;     // luci finte massime nello shader
constexpr bool  ENABLE_VFX            = true; // particelle 2D: scintillio/confetti in movimento   // particelle e blob shadow attivi
constexpr bool  ENABLE_DEBUG_ZONE_COLORS = false; // false = colori artistici, F1 per i colori tecnici

// Parametri del personaggio e della camera
constexpr float PLAYER_MOVE_SPEED       = 0.48f; // velocita' massima (unita' mondo/s, ~50 celle/s)
constexpr float PLAYER_ACCEL_RATE       = 7.0f;  // morbidezza di partenza/arresto
constexpr float PLAYER_TURN_SPEED       = 2.5f;  // velocita' rotazione personaggio (rad/s)
constexpr int   PLAYER_MAX_STEP_UP      = 2;     // massimo dislivello scalabile (in voxel)
constexpr float CAMERA_INITIAL_DISTANCE = 2.24f;  // distanza iniziale (voxel piu' leggibili)
constexpr float CAMERA_MIN_DISTANCE     = 1.35f;  // zoom minimo (camera piu' vicina)
constexpr float CAMERA_MAX_DISTANCE     = 3.1f;  // zoom massimo (camera piu' lontana)
constexpr float CAMERA_ZOOM_SPEED       = 2.0f;  // velocita' zoom col D-pad (unita'/s)
constexpr float CAMERA_PITCH            = 0.70f; // diorama basso stile Minecraft Dungeons: facce, cliffs e strutture leggibili
constexpr float CAMERA_INITIAL_YAW      = 0.7853982f; // diagonale isometrica iniziale
constexpr float CAMERA_TURN_SPEED       = 1.8f;  // rotazione camera con stick destro / Q-E
constexpr float MOVE_STICK_DEADZONE     = 0.15f; // zona morta stick sinistro
constexpr float CAMERA_STICK_DEADZONE   = 0.15f; // zona morta stick destro

// ----------------------------------------------------------------------------
// Tipi di blocco e colori associati (colori invariati)
// ----------------------------------------------------------------------------
enum BlockId : uint8_t {
    AIR    = 0,
    PLAIN  = 1, // RED (path / fondale)
    SLOPE  = 2, // GREEN
    PEAK   = 3, // YELLOW
    WALL   = 4, // ORANGE
    VOID_PEAK = 5, // cima gialla decorativa nel void
    VOID_ROCK = 6, // fianco arancione decorativo nel void
    // Materiali della palette artistica (Fase A): solo colore, stessa griglia voxel.
    PATH_DIRT = 7, PATH_STONE = 8, GRASS = 9, GRASS_DARK = 10, MOSS = 11,
    ROCK = 12, ROCK_DARK = 13, CLIFF = 14, WOOD = 15, WOOD_DARK = 16,
    LEAVES = 17, LEAVES_DARK = 18, LEAVES_LIGHT = 19, LEAVES_PINK = 20,
    LEAVES_PINK_LIGHT = 21, LEAVES_PINK_DARK = 22,
    FLOWER_RED = 23, FLOWER_YELLOW = 24, FLOWER_WHITE = 25,
    CRYSTAL_CYAN = 26, CRYSTAL_PURPLE = 27, CRYSTAL_BLUE = 28, LAVA = 29, WATER = 30,
    LANTERN = 31, PORTAL = 32,
    ROOF_RED = 33, FABRIC_RED = 34, FABRIC_WHITE = 35, METAL_DARK = 36,
    GRASS_TUFT = 37, VINE = 38, FARM_SOIL = 39, CROP = 40, MUSHROOM_GLOW = 41,
    WINDOW_GLOW = 42, PRODUCE_RED = 43, PRODUCE_YELLOW = 44,
    PLASTER = 45, STONE_BRICK = 46, GLASS = 47, ROOF_DARK = 48,
    CLOTH_BLUE = 49, HAY = 50, CLAY = 51, FLOWER_PURPLE = 52, FLOWER_PINK = 53,
    WATER_DEEP = 54, WATER_FOAM = 55, SAND = 56,
    // Materiali prop complesse: varianti per usura, giunti e dettagli
    // strutturali. Stessa griglia voxel, silhouette chunky invariata.
    WOOD_LIGHT = 57, WOOD_WEATHERED = 58, ROPE = 59, IRON = 60, BRASS = 61,
    STONE_LIGHT = 62, STONE_WORN = 63, MORTAR = 64, TILE_LIGHT = 65,
    TILE_DARK = 66, PLASTER_WORN = 67, FABRIC_GREEN = 68, FABRIC_PURPLE = 69,
    LEATHER = 70, EMBER = 71, ASH = 72, ORE = 73, BARK = 74, LEAF_FRUIT = 75,
    WINDOW_AMBER = 76, WINDOW_CORE = 77, PORTAL_CORE = 78,
    CLOUD = 79, SNOW = 80,
    // Castello nel void: materiali animati in shader (texcoord dungeon)
    BANNER_PURPLE = 81, BANNER_GOLD = 82, CLOUD_SOFT = 83,
    WATERFALL = 84, LEAVES_VOID = 85, LEAVES_VOID_PINK = 86
};

// Biomi della mappa (Fase B): uno per colonna, transizioni graduali col rumore.
enum BiomeId : uint8_t {
    BIOME_MEADOW = 0, // villaggio, erba chiara, alberi e fiori
    BIOME_FOREST = 1, // foresta, muschio, rovine
    BIOME_CRYSTAL = 2, // miniere e cristalli vicino alle montagne/grotte
    BIOME_PORTAL = 3  // alone attorno al portale/altare
};

// Allocazione dinamica (piu' sicura su Windows/MinGW per 512x48x512)
static std::vector<uint8_t> gridData;   // voxel del mondo
static std::vector<float>   shapeMask;  // sagoma della mappa (0..1)
static std::vector<float>   pathMask;   // sentiero rosso (0..1)
static std::vector<float>   valleyMask; // vicinanza al sentiero: 1 sul rosso, 0 a spalla completata
static std::vector<int>     heightMap;  // altezza del terreno per colonna
static std::vector<float>   floatHeightMap; // altezze continue prima della quantizzazione voxel
static std::vector<float>   pathDistance;   // distanza dal sentiero rosso piu' vicino
static std::vector<float>   coreMask;   // sagoma originale, senza estensioni
static std::vector<uint8_t> biomeMap;       // bioma per colonna (BiomeId)
static std::vector<uint8_t> decoOccupancy;  // 1 = cella occupata da una decorazione
static std::vector<uint8_t> decoBlocked;    // 1 = colonna bloccata da decorazione solida (BFS)
static uint32_t gWorldSeed = 1u;            // seed della mappa corrente
static bool gDebugZoneColors = ENABLE_DEBUG_ZONE_COLORS; // toggle F1: colori tecnici
// Ambiente AAA: ciclo giorno/notte, meteo, stagioni, vento globale coerente.
// F2 ora, F3 meteo, F4 stagione; --env preset per demo deterministiche.
struct EnvState {
    float dayT = 0.36f;      // 0 alba, 0.25 mezzogiorno, 0.5 tramonto, 0.75 mezzanotte
    int weather = 0;         // 0 sereno, 1 pioggia, 2 neve, 3 nebbia/tempesta
    int season = 1;          // 0 primavera, 1 estate, 2 autunno, 3 inverno
    float windAngle = 0.7f;  // direzione vento unica (erba/alberi/stendardi/nuvole/particelle)
    float windStrength = 1.0f;
    bool preset = false;     // preset demo: ciclo fermo
};
static EnvState gEnv;
static const char* envWeatherName(int w){ return w==1?"pioggia":(w==2?"neve":(w==3?"nebbia":"sereno")); }
static const char* envSeasonName(int s){ return s==0?"primavera":(s==2?"autunno":(s==3?"inverno":"estate")); }

// ----------------------------------------------------------------------------
// Generatore pseudocasuale semplice e riproducibile (LCG)
// ----------------------------------------------------------------------------
struct Rng {
    uint32_t s; // stato del generatore

    // Avanza lo stato e restituisce un intero casuale
    uint32_t next() { s = s * 1664525u + 1013904223u; return s; }

    // Numero casuale in [0, 1)
    float f() { return (float)(next() >> 8) / 16777216.0f; }

    // Numero casuale in [a, b]
    float range(float a, float b) { return a + (b - a) * f(); }
};

// ----------------------------------------------------------------------------
// Le tre montagne: massicci gaussiani ellittici e ruotati
// ----------------------------------------------------------------------------
struct Massif {
    float x, z;      // centro del massiccio
    float sx, sz;    // semi-assi
    float angle;     // rotazione
    float height;    // altezza massima
};

// Valori attuali delle montagne (vengono rigenerati a ogni avvio)
static Massif MASSIFS[3] = {
    { 250.0f, 505.0f, 67.5f, 50.0f, -0.6f, 24.0f },
    { 455.0f, 470.0f, 60.0f, 45.0f,  0.4f, 28.0f },
    { 837.5f, 485.0f, 77.5f, 57.5f, -0.2f, 34.0f },
};

// Genera posizioni, dimensioni e altezze casuali delle montagne.
// Parto dai valori originali: la zona resta simile, ma ogni mappa cambia.
static void generateMassifs(uint32_t seed) {
    // Valori di base: stessa forma e stessa zona di partenza
    static const Massif base[3] = {
        { 250.0f, 505.0f, 67.5f, 50.0f, -0.6f, 24.0f },
        { 455.0f, 470.0f, 60.0f, 45.0f,  0.4f, 28.0f },
        { 837.5f, 485.0f, 77.5f, 57.5f, -0.2f, 34.0f },
    };

    // Generatore dedicato alle montagne
    Rng rng = { seed ? (seed ^ 0x9a356e1fu) : 5u };

    for (int i = 0; i < 3; i++) {
        MASSIFS[i].x      = base[i].x + rng.range(-55.0f, 55.0f);        // spostamento lungo X
        MASSIFS[i].z      = base[i].z + rng.range(-40.0f, 40.0f);        // spostamento lungo Z
        MASSIFS[i].sx     = base[i].sx * rng.range(0.85f, 1.15f);        // larghezza variabile
        MASSIFS[i].sz     = base[i].sz * rng.range(0.85f, 1.15f);        // profondita' variabile
        MASSIFS[i].angle  = base[i].angle + rng.range(-0.25f, 0.25f);    // rotazione variabile
        // Montagne interne piu' basse rispetto alla catena sul bordo
        MASSIFS[i].height = base[i].height * rng.range(0.55f, 0.72f);    // altezza variabile
    }
}

// Prosecuzione del sentiero: punti di controllo di base presi dal disegno.
// In generateShapeAndPath ogni punto viene spostato casualmente.
static const Vector2 ROUTE_EXT_BASE[8] = {
    { 1155.0f, 627.5f }, { 1337.5f, 730.0f }, { 1445.0f, 950.0f }, { 1640.0f, 1050.0f },
    { 1795.0f, 962.5f }, { 1845.0f, 675.0f }, { 1830.0f, 400.0f }, { 1725.0f, 245.0f },
};

// Interpolazione Catmull-Rom su 4 punti di controllo (per curve morbide)
static Vector2 catmullRom(Vector2 a, Vector2 b, Vector2 c, Vector2 d, float t) {
    auto f = [t](float p0, float p1, float p2, float p3) {
        return 0.5f * (2.0f * p1 + (p2 - p0) * t
             + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t * t
             + (3.0f * p1 - p0 - 3.0f * p2 + p3) * t * t * t);
    };
    return { f(a.x, b.x, c.x, d.x), f(a.y, b.y, c.y, d.y) };
}

// Indice lineare nel grid 3D dei voxel
static inline size_t gridIdx(int x, int y, int z) {
    return (static_cast<size_t>(x) * WORLD_Y + static_cast<size_t>(y)) * WORLD_Z + static_cast<size_t>(z);
}

// Indice lineare nelle mappe 2D (sagoma, sentiero, altezze)
static inline size_t mapIdx(int x, int z) {
    return static_cast<size_t>(x) * WORLD_Z + static_cast<size_t>(z);
}

// ----------------------------------------------------------------------------
// Chunk e accesso al mondo
// ----------------------------------------------------------------------------
struct Chunk {
    bool isDirty = true;  // true se la mesh va ricostruita
    bool hasMesh = false; // true se esiste una mesh caricata
    Mesh mesh    = { 0 }; // mesh raylib del chunk (terreno + prop non micro)
    int vertexCount = 0;  // vertici mesh (statistica rendering)
    // Prop complesse ricreate in micro-voxel 1/4: mesh separate (split a
    // 15000 quad per non superare gli indici a 16 bit), stessa culling.
    std::vector<Mesh> microMeshes;
    int microVertexCount = 0;
    int microQuadCount = 0;
    int microRawFaces = 0;
};

static std::vector<Chunk> chunks;

// Restituisce il chunk alle coordinate (cx, cz)
static inline Chunk& getChunk(int cx, int cz) {
    return chunks[static_cast<size_t>(cz) * CHUNKS_X + static_cast<size_t>(cx)];
}

// Controlla se le coordinate sono dentro il mondo
static inline bool inWorld(int x, int y, int z) {
    return (x >= 0 && x < WORLD_X && y >= 0 && y < WORLD_Y && z >= 0 && z < WORLD_Z);
}

// Controlla se la cella contiene un blocco solido
static inline bool isSolid(int x, int y, int z) {
    if (!inWorld(x, y, z)) return false;
    return gridData[gridIdx(x, y, z)] != AIR;
}

// Segna un chunk come da ricostruire
static void markChunkDirty(int cx, int cz) {
    if (cx < 0 || cx >= CHUNKS_X || cz < 0 || cz >= CHUNKS_Z) return;
    getChunk(cx, cz).isDirty = true;
}

// Scrive un blocco nel mondo e segna i chunk coinvolti come da ricostruire
static void setBlock(int x, int y, int z, uint8_t id) {
    if (!inWorld(x, y, z)) return;
    size_t idx = gridIdx(x, y, z);
    if (gridData[idx] == id) return;

    gridData[idx] = id;
    int cx = x / CHUNK_SIZE;
    int cz = z / CHUNK_SIZE;
    markChunkDirty(cx, cz);

    // Se il blocco e' sul bordo del chunk, segno anche il chunk vicino
    int lx = x % CHUNK_SIZE;
    int lz = z % CHUNK_SIZE;
    if (lx == 0)                markChunkDirty(cx - 1, cz);
    if (lx == CHUNK_SIZE - 1)   markChunkDirty(cx + 1, cz);
    if (lz == 0)                markChunkDirty(cx, cz - 1);
    if (lz == CHUNK_SIZE - 1)   markChunkDirty(cx, cz + 1);
}

// ----------------------------------------------------------------------------
// Strutture e funzioni matematiche per il terreno
// ----------------------------------------------------------------------------
struct HillPeak {
    float x, z;       // posizione del picco
    float sigma;      // raggio della gaussiana
    float amplitude;  // altezza del picco
    bool  isSpire;    // true: guglia aguzza
};

// Hash casuale deterministico per coordinate intere 2D
static float hash2D(int x, int z, uint32_t seed) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)z * 668265263u + seed * 2246822519u;
    h ^= h >> 16; h *= 0x7feb352du;
    h ^= h >> 15; h *= 0x846ca68bu;
    h ^= h >> 16;
    return (float)(h & 0xffffffu) / 16777216.0f;
}

// Interpolazione morbida tra e0 ed e1
static float smoothStep(float e0, float e1, float x) {
    float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// Rumore di valore continuo 2D (interpolato bilinearmente)
static float valueNoise(float x, float z, uint32_t seed) {
    int xi = (int)floorf(x), zi = (int)floorf(z);
    float u = smoothStep(0.0f, 1.0f, x - xi);
    float v = smoothStep(0.0f, 1.0f, z - zi);
    float a = hash2D(xi, zi, seed),     b = hash2D(xi + 1, zi, seed);
    float c = hash2D(xi, zi + 1, seed), d = hash2D(xi + 1, zi + 1, seed);
    return (a + (b - a) * u) + ((c + (d - c) * u) - (a + (b - a) * u)) * v;
}

// Rumore frattale (fBM) con 3 ottave: usato per deformare la sagoma
static float fbm(float x, float z, uint32_t seed) {
    float sum = 0.0f, amp = 0.5f, freq = 1.0f, norm = 0.0f;
    for (int i = 0; i < 3; i++) {
        sum  += amp * valueNoise(x * freq, z * freq, seed + i * 101u);
        norm += amp;
        amp  *= 0.5f;
        freq *= 2.0f;
    }
    return sum / norm;
}

// Rumore Perlin 2D: a differenza del value noise non crea grandi zone quasi
// piatte attorno ai punti della griglia. Restituisce circa [-1, 1].
static float perlinNoise(float x, float z, uint32_t seed) {
    int xi = (int)floorf(x), zi = (int)floorf(z);
    float xf = x - (float)xi, zf = z - (float)zi;
    auto fade = [](float t) { return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); };
    float u = fade(xf), v = fade(zf);

    auto gradientDot = [&](int gx, int gz, float dx, float dz) {
        // Otto direzioni deterministiche, senza tabelle di permutazione.
        int dir = (int)(hash2D(gx, gz, seed) * 8.0f) & 7;
        static const float gradients[8][2] = {
            { 1.0f, 0.0f }, { 0.7071f, 0.7071f }, { 0.0f, 1.0f }, { -0.7071f, 0.7071f },
            { -1.0f, 0.0f }, { -0.7071f, -0.7071f }, { 0.0f, -1.0f }, { 0.7071f, -0.7071f }
        };
        return gradients[dir][0] * dx + gradients[dir][1] * dz;
    };

    float n00 = gradientDot(xi,     zi,     xf,        zf);
    float n10 = gradientDot(xi + 1, zi,     xf - 1.0f, zf);
    float n01 = gradientDot(xi,     zi + 1, xf,        zf - 1.0f);
    float n11 = gradientDot(xi + 1, zi + 1, xf - 1.0f, zf - 1.0f);
    float nx0 = n00 + (n10 - n00) * u;
    float nx1 = n01 + (n11 - n01) * u;
    return std::clamp((nx0 + (nx1 - nx0) * v) * 1.4142f, -1.0f, 1.0f);
}

// fBM Perlin normalizzato: le ottave alte aggiungono variazione senza
// trasformare il verde in una parete, perche' la loro ampiezza e' piccola.
static float fbmPerlin(float x, float z, uint32_t seed, int octaves = 4) {
    float sum = 0.0f, amp = 0.55f, freq = 1.0f, norm = 0.0f;
    for (int i = 0; i < octaves; i++) {
        sum += amp * perlinNoise(x * freq, z * freq, seed + (uint32_t)i * 101u);
        norm += amp;
        amp *= 0.48f;
        freq *= 2.03f;
    }
    return (norm > 0.0f) ? sum / norm : 0.0f;
}

// Profilo verticale a due regimi: dolce e percorribile nel verde, poi
// progressivamente ripido nel giallo. Questo e' il punto che crea la
// barriera prima del void senza rendere ripida anche la salita verde.
static float steepenYellow(float h) {
    if (h <= YELLOW_START_HEIGHT) return h;
    float excess = h - YELLOW_START_HEIGHT;
    return YELLOW_START_HEIGHT + excess * 2.35f + excess * excess * 0.040f;
}

// Distanza 2D di un punto dal segmento (ax,az)-(bx,bz)
static float distToSegment2D(float px, float pz, float ax, float az, float bx, float bz) {
    float vx = bx - ax, vz = bz - az;
    float wx = px - ax, wz = pz - az;
    float len2 = vx * vx + vz * vz;
    float t = (len2 > 1e-5f) ? std::clamp((wx * vx + wz * vz) / len2, 0.0f, 1.0f) : 0.0f;
    float cx = ax + t * vx, cz = az + t * vz;
    float dx = px - cx, dz = pz - cz;
    return sqrtf(dx * dx + dz * dz);
}

// ----------------------------------------------------------------------------
// FASE 1: Sagoma organica irregolare + sentiero + diramazioni
// ----------------------------------------------------------------------------
struct Lobe {
    float x, z;       // centro del lobo
    float rx, rz;     // semi-assi
    float angle;      // rotazione
};

// Un ramo del sentiero rosso:
// points = polilinea levigata; endsInCave = true se porta a una grotta,
// false se finisce in un vicolo cieco.
struct PathBranch {
    std::vector<Vector2> points;
    bool endsInCave = false;
};

// Diramazioni generate nell'ultima chiamata a generateBranches
static std::vector<PathBranch> branches;

// Copia del percorso principale: usata dalle decorazioni (lanterne lungo il sentiero)
static std::vector<Vector2> mainRouteGlobal;

// Gruppi compatti di montagne (bordo e interno), rigenerati a ogni mappa
static std::vector<Massif> CLUSTER_MASSIFS;

// Una grotta dentro una montagna: sentiero rosso in superficie fino all'ingresso,
// poi tunnel in salita verso una camera interna.
struct MountainCave {
    int rimIndex = -1;              // indice della montagna in CLUSTER_MASSIFS
    std::vector<Vector2> path;      // sentiero rosso in superficie verso l'ingresso
    Vector2 entrance = { 0, 0 };    // punto d'ingresso alla base della montagna
    Vector2 center = { 0, 0 };      // centro della montagna (camera interna)
};

static std::vector<MountainCave> mountainCaves; // grotte delle montagne dell'ultima mappa

// Genera da 6 a 9 diramazioni sinuose del sentiero principale.
// Ogni ramo parte da un punto casuale del sentiero e cammina piegando,
// fermandosi prima di uscire dal mondo o di incrociare altri percorsi.
static void generateBranches(uint32_t seed, const std::vector<Vector2>& mainRoute) {
    branches.clear();

    // Generatore dedicato alle diramazioni
    Rng rng = { seed ? (seed ^ 0x6a09e667u) : 11u };

    const int routeCount = (int)mainRoute.size();
    if (routeCount < 8) return; // senza percorso principale non posso creare rami

    // Numero di diramazioni casuale: da 8 a 14
    const int branchCount = 6 + (int)(rng.f() * 4.0f);
    const float stepLen = 24.0f; // passo base della camminata sinuosa

    // Calcola la distanza minima tra un punto e una polilinea
    auto distToPolyline = [](float px, float pz, const std::vector<Vector2>& pts) {
        float best = 1e9f;
        for (size_t i = 0; i + 1 < pts.size(); i++)
            best = std::min(best, distToSegment2D(px, pz, pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y));
        return best;
    };

    // Calcola la distanza minima tra un punto e i rami gia' creati
    auto distToOtherBranches = [&](float px, float pz) {
        float best = 1e9f;
        for (const PathBranch& other : branches)
            best = std::min(best, distToPolyline(px, pz, other.points));
        return best;
    };

    for (int b = 0; b < branchCount; b++) {
        PathBranch branch;
        bool created = false;

        // Riprovo piu' volte se il punto di partenza o il tracciato non vanno bene
        for (int attempt = 0; attempt < 30 && !created; attempt++) {
            // 1) Punto di partenza casuale sul sentiero principale
            int seg = 1 + (int)(rng.f() * (float)std::max(1, routeCount - 3));
            seg = std::clamp(seg, 0, routeCount - 2);
            float t = rng.f();
            Vector2 start = {
                mainRoute[seg].x + (mainRoute[seg + 1].x - mainRoute[seg].x) * t,
                mainRoute[seg].y + (mainRoute[seg + 1].y - mainRoute[seg].y) * t
            };

            // Evito partenze troppo vicine ad altri rami
            if (distToOtherBranches(start.x, start.y) < 80.0f) continue;

            // 2) Direzione: perpendicolare al sentiero, con lato e angolo casuali
            float tangentX = mainRoute[seg + 1].x - mainRoute[seg].x;
            float tangentZ = mainRoute[seg + 1].y - mainRoute[seg].y;
            float tangentLen = std::max(0.001f, hypotf(tangentX, tangentZ));
            tangentX /= tangentLen;
            tangentZ /= tangentLen;
            float side = (rng.f() < 0.5f) ? 1.0f : -1.0f;
            float baseAngle = atan2f(tangentZ, tangentX) + side * 1.5707963f + rng.range(-0.35f, 0.35f);

            // 3) Camminata sinuosa: a ogni passo cambio direzione,
            //    con un richiamo leggero alla direzione di uscita
            std::vector<Vector2> controlPoints;
            controlPoints.push_back(start);
            Vector2 p = start;
            float angle = baseAngle;
            float targetLength = rng.range(150.0f, 340.0f);
            float traveled = 0.0f;

            while (traveled < targetLength) {
                // Curva marcata e irregolare, ma sempre attratta verso l'uscita
                angle += rng.range(-0.85f, 0.85f);
                angle += (baseAngle - angle) * 0.18f;
                p.x += cosf(angle) * stepLen;
                p.y += sinf(angle) * stepLen;
                traveled += stepLen;

                // Non esco dal mondo
                if (p.x < 50.0f || p.x > WORLD_X - 50.0f || p.y < 50.0f || p.y > WORLD_Z - 50.0f) break;
                // Non torno sul sentiero principale (evita anelli e aree rosse unite)
                if (traveled > 100.0f && distToPolyline(p.x, p.y, mainRoute) < 82.0f) break;
                // Non incrocio altri rami (distanza ampia: i sentieri larghi non si fondono)
                if (distToOtherBranches(p.x, p.y) < 96.0f) break;

                // Non incrocio me stesso (controllo i punti non recenti)
                bool selfCross = false;
                for (size_t k = 0; k + 4 < controlPoints.size(); k++) {
                    if (hypotf(p.x - controlPoints[k].x, p.y - controlPoints[k].y) < 68.0f) {
                        selfCross = true;
                        break;
                    }
                }
                if (selfCross) break;

                controlPoints.push_back(p);
            }

            if (controlPoints.size() < 4) continue; // ramo troppo corto: riprovo

            // 4) Levigatura con Catmull-Rom (stesso approccio del sentiero principale)
            branch.points.clear();
            std::vector<Vector2> padded;
            padded.push_back(controlPoints.front());
            padded.insert(padded.end(), controlPoints.begin(), controlPoints.end());
            padded.push_back(controlPoints.back());

            for (size_t i = 1; i + 2 < padded.size(); i++) {
                for (int s = 1; s <= 8; s++) {
                    Vector2 q = catmullRom(padded[i - 1], padded[i], padded[i + 1], padded[i + 2], s / 8.0f);
                    // Tengo solo i punti dentro il mondo
                    if (q.x < 10.0f || q.x > WORLD_X - 10.0f || q.y < 10.0f || q.y > WORLD_Z - 10.0f) continue;
                    branch.points.push_back(q);
                }
            }

            if (branch.points.size() < 12) continue; // troppo corto dopo la levigatura: riprovo

            // Circa meta' dei rami porta a una grotta, il resto sono vicoli ciechi
            branch.endsInCave = (rng.f() < 0.5f);

            branches.push_back(branch);
            created = true;
        }
    }
}

// Punto piu' vicino su una polilinea: restituisce il punto e la distanza
static Vector2 closestPointOnPolyline(float px, float pz, const std::vector<Vector2>& pts, float& outDist) {
    Vector2 bestPoint = { 0.0f, 0.0f };
    float bestDist = 1e9f;

    for (size_t i = 0; i + 1 < pts.size(); i++) {
        float ax = pts[i].x, az = pts[i].y;
        float bx = pts[i + 1].x, bz = pts[i + 1].y;
        float vx = bx - ax, vz = bz - az;
        float wx = px - ax, wz = pz - az;
        float len2 = vx * vx + vz * vz;
        float t = (len2 > 1e-5f) ? std::clamp((wx * vx + wz * vz) / len2, 0.0f, 1.0f) : 0.0f;
        float qx = ax + t * vx, qz = az + t * vz;
        float d = hypotf(px - qx, pz - qz);
        if (d < bestDist) {
            bestDist = d;
            bestPoint = { qx, qz };
        }
    }
    outDist = bestDist;
    return bestPoint;
}

// Aggiunge terra attorno a una polilinea (stessa regola dei rami: margine 20..36)
static void addBranchTerrain(const std::vector<Vector2>& pts, uint32_t seed) {
    if (pts.empty()) return;

    // Riquadro che contiene la polilinea piu' il margine massimo
    const float reach = 130.0f; // copre margine e deformazione del rumore
    float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;
    for (const Vector2& p : pts) {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minZ = std::min(minZ, p.y); maxZ = std::max(maxZ, p.y);
    }
    int x0 = std::clamp((int)floorf(minX - reach), 0, WORLD_X - 1);
    int x1 = std::clamp((int)ceilf(maxX + reach), 0, WORLD_X - 1);
    int z0 = std::clamp((int)floorf(minZ - reach), 0, WORLD_Z - 1);
    int z1 = std::clamp((int)ceilf(maxZ + reach), 0, WORLD_Z - 1);

    for (int x = x0; x <= x1; x++) {
        for (int z = z0; z <= z1; z++) {
            float warp = (fbm(x * 0.0088f, z * 0.0088f, seed + 233u) - 0.5f) * 90.0f
                       + (fbm(x * 0.028f, z * 0.028f, seed + 311u) - 0.5f) * 26.0f;
            float minD = 1e9f;
            for (size_t i = 0; i + 1 < pts.size(); i++) {
                minD = std::min(minD, distToSegment2D((float)x, (float)z,
                                pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y));
            }
            float m = 1.0f - smoothStep(34.0f, 62.0f, minD + warp);
            float& mask = shapeMask[mapIdx(x, z)];
            mask = std::max(mask, m);
        }
    }
}

// Fattore di larghezza del sentiero in un punto (0.58..1.05).
// La variazione e' lenta: tratti riconoscibili, ma mai piazze enormi.
static float pathWidthFactor(float x, float z, uint32_t seed) {
    float n = fbm(x * 0.006f, z * 0.006f, seed + 811u);
    float broad = smoothStep(0.34f, 0.62f, n);
    return 0.58f + 0.47f * broad;
}

// Aggiunge il sentiero rosso di una polilinea al pathMask.
// La larghezza varia in modo procedurale lungo il percorso (tratti stretti e larghi).
static void addPathMask(const std::vector<Vector2>& pts, float pathHalfWidth, float pathFeather, uint32_t seed) {
    if (pts.empty()) return;

    // valleyMask ora misura solo la vicinanza al sentiero: 1 sul rosso,
    // 0 quando la spalla verde ha finito di salire. Non appiattisce piu'
    // una fascia enorme attorno al percorso.
    const float valleyFeather = GREEN_SHOULDER_WIDTH;
    const int reach = (int)ceilf(pathHalfWidth + std::max(pathFeather, valleyFeather)) + 1;
    float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;
    for (const Vector2& p : pts) {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minZ = std::min(minZ, p.y); maxZ = std::max(maxZ, p.y);
    }
    int x0 = std::clamp((int)floorf(minX) - reach, 0, WORLD_X - 1);
    int x1 = std::clamp((int)ceilf(maxX) + reach, 0, WORLD_X - 1);
    int z0 = std::clamp((int)floorf(minZ) - reach, 0, WORLD_Z - 1);
    int z1 = std::clamp((int)ceilf(maxZ) + reach, 0, WORLD_Z - 1);

    for (int x = x0; x <= x1; x++) {
        for (int z = z0; z <= z1; z++) {
            size_t idx = mapIdx(x, z);
            float smask = shapeMask[idx];
            if (smask <= 0.01f) continue;

            // Punto piu' vicino sul sentiero: la larghezza dipende da quel punto
            float nearestDist = 0.0f;
            Vector2 nearest = closestPointOnPolyline((float)x, (float)z, pts, nearestDist);
            float widthFactor = pathWidthFactor(nearest.x, nearest.y, seed);
            float halfWidth = pathHalfWidth * widthFactor;
            float feather = pathFeather * widthFactor;

            pathDistance[idx] = std::min(pathDistance[idx], nearestDist);

            // Bordo organico ma controllato: prima il rumore poteva allargare
            // il rosso di decine di celle e rendere il percorso dispersivo.
            float edgeNoise = (fbm((float)x * 0.025f, (float)z * 0.025f, seed + 123u) - 0.5f) * 12.0f
                            + (fbm((float)x * 0.07f,  (float)z * 0.07f,  seed + 321u) - 0.5f) * 5.0f;
            float noisyDist = nearestDist + edgeNoise;

            float p = 1.0f - smoothStep(halfWidth, halfWidth + feather, noisyDist);
            pathMask[idx] = std::max(pathMask[idx], p * smask);
            float v = 1.0f - smoothStep(halfWidth + 4.0f, halfWidth + valleyFeather, nearestDist);
            valleyMask[idx] = std::max(valleyMask[idx], v * smask);
        }
    }
}

// Genera gruppi compatti di montagne ("mussate") sul bordo e all'interno
// della zona verde. Le montagne di ogni gruppo sono vicine e sovrapposte.
// Le cime gialle hanno pendii lunghi (sigma grande) per una salita graduale
// dal verde al giallo, con colline verdi di raccordo attorno ai gruppi.
static void generateMountainClusters(uint32_t seed) {
    CLUSTER_MASSIFS.clear();
    Rng rng = { seed ? (seed ^ 0x3c6ef372u) : 23u };

    // Aggiunge un gruppo compatto di montagne attorno a un centro
    auto addCluster = [&](Vector2 center, int massifCount, float radius,
                          float minHeight, float maxHeight, float minSigma, float maxSigma) {
        for (int i = 0; i < massifCount; i++) {
            // La prima montagna e' al centro; le altre si sovrappongono attorno
            float angle = rng.range(0.0f, 6.2831853f);
            float dist = (i == 0) ? 0.0f : rng.range(0.25f, 1.0f) * radius;
            Massif m;
            m.x = center.x + cosf(angle) * dist;
            m.z = center.y + sinf(angle) * dist;
            if (m.x < 30.0f || m.x > WORLD_X - 30.0f || m.z < 30.0f || m.z > WORLD_Z - 30.0f) continue;
            m.sx = rng.range(minSigma, maxSigma);
            m.sz = rng.range(minSigma * 0.8f, maxSigma * 0.9f);
            m.angle = rng.range(0.0f, 3.14159265f);
            // La montagna centrale e' la piu' alta; le altre calano verso il bordo del gruppo
            float heightFactor = (i == 0) ? 1.0f : rng.range(0.60f, 0.88f);
            m.height = rng.range(minHeight, maxHeight) * heightFactor;
            CLUSTER_MASSIFS.push_back(m);
        }

        // Colline verdi di raccordo attorno al gruppo: salgono piano verso le cime
        int skirtCount = 1;
        for (int i = 0; i < skirtCount; i++) {
            float angle = rng.range(0.0f, 6.2831853f);
            float dist = radius * rng.range(1.0f, 1.5f);
            Massif skirt;
            skirt.x = center.x + cosf(angle) * dist;
            skirt.z = center.y + sinf(angle) * dist;
            if (skirt.x < 30.0f || skirt.x > WORLD_X - 30.0f || skirt.z < 30.0f || skirt.z > WORLD_Z - 30.0f) continue;
            skirt.sx = rng.range(55.0f, 82.0f);
            skirt.sz = rng.range(50.0f, 76.0f);
            skirt.angle = rng.range(0.0f, 3.14159265f);
            // Altezza sotto 19: resta verde e fa da collina di raccordo
            skirt.height = rng.range(6.0f, 10.0f);
            CLUSTER_MASSIFS.push_back(skirt);
        }
    };

    // 1) Centri dei gruppi sul bordo della zona verde
    std::vector<Vector2> borderCenters;
    {
        std::vector<Vector2> candidates;
        const float minMask = 0.45f, maxMask = 0.75f;
        for (int x = 0; x < WORLD_X; x += 15) {
            for (int z = 0; z < WORLD_Z; z += 15) {
                float sm = shapeMask[mapIdx(x, z)];
                if (sm < minMask || sm > maxMask) continue;
                if (pathMask[mapIdx(x, z)] > 0.25f) continue; // niente montagne sul sentiero
                if (x < 100 || x > WORLD_X - 100 || z < 100 || z > WORLD_Z - 100) continue;
                candidates.push_back({ (float)x, (float)z });
            }
        }
        // Mescolo i candidati per una distribuzione uniforme lungo il bordo
        for (size_t i = candidates.size(); i > 1; i--) {
            size_t j = (size_t)(rng.f() * (float)i) % i;
            std::swap(candidates[i - 1], candidates[j]);
        }
        const float clusterSpacing = 165.0f; // distanza tra un gruppo e l'altro
        for (const Vector2& c : candidates) {
            bool tooClose = false;
            for (const Vector2& other : borderCenters) {
                if (hypotf(c.x - other.x, c.y - other.y) < clusterSpacing) { tooClose = true; break; }
            }
            if (tooClose) continue;
            borderCenters.push_back(c);
        }
    }

    // Gruppi sul bordo: piu' alti e con cime gialle
    for (const Vector2& center : borderCenters) {
        int massifCount = 2 + (int)(rng.f() * 3.0f); // 2..4 montagne sovrapposte
        float radius = rng.range(42.0f, 64.0f);
        float minSigma = rng.range(48.0f, 64.0f);
        float maxSigma = minSigma + rng.range(12.0f, 20.0f);
        addCluster(center, massifCount, radius, 20.0f, 27.0f, minSigma, maxSigma);
    }

    // 2) Centri dei gruppi all'interno della zona verde
    std::vector<Vector2> innerCenters;
    {
        std::vector<Vector2> candidates;
        for (int x = 100; x < WORLD_X - 100; x += 25) {
            for (int z = 100; z < WORLD_Z - 100; z += 25) {
                if (shapeMask[mapIdx(x, z)] < 0.62f) continue; // solo terra piena
                if (pathMask[mapIdx(x, z)] > 0.15f) continue; // niente montagne sul sentiero
                candidates.push_back({ (float)x, (float)z });
            }
        }
        for (size_t i = candidates.size(); i > 1; i--) {
            size_t j = (size_t)(rng.f() * (float)i) % i;
            std::swap(candidates[i - 1], candidates[j]);
        }
        const int maxInnerClusters = 4 + (int)(rng.f() * 3.0f); // 4..6 gruppi interni
        const float innerSpacing = 225.0f;
        for (const Vector2& c : candidates) {
            if ((int)innerCenters.size() >= maxInnerClusters) break;
            bool tooClose = false;
            for (const Vector2& other : borderCenters) {
                if (hypotf(c.x - other.x, c.y - other.y) < innerSpacing) { tooClose = true; break; }
            }
            if (!tooClose) {
                for (const Vector2& other : innerCenters) {
                    if (hypotf(c.x - other.x, c.y - other.y) < innerSpacing) { tooClose = true; break; }
                }
            }
            if (tooClose) continue;
            innerCenters.push_back(c);
        }
    }

    // Gruppi interni: piu' bassi e morbidi, sempre con cime gialle graduate
    for (const Vector2& center : innerCenters) {
        int massifCount = 2 + (int)(rng.f() * 3.0f); // 2..4 montagne sovrapposte
        float radius = rng.range(40.0f, 58.0f);
        float minSigma = rng.range(48.0f, 66.0f);
        float maxSigma = minSigma + rng.range(12.0f, 20.0f);
        addCluster(center, massifCount, radius, 12.0f, 18.0f, minSigma, maxSigma);
    }
}

// Genera da 3 a 6 grotte dentro le montagne (gruppi sul bordo o interni).
// Per ognuna crea un sentiero rosso in superficie dal sentiero principale
// fino all'ingresso alla base della montagna.
static void generateMountainCaves(uint32_t seed, const std::vector<Vector2>& mainRoute) {
    mountainCaves.clear();
    if (CLUSTER_MASSIFS.empty()) return;

    Rng rng = { seed ? (seed ^ 0xa54ff53au) : 31u };

    // Numero di grotte sulle montagne: da 3 a 6
    int desired = 3 + (int)(rng.f() * 4.0f);
    if (desired > (int)CLUSTER_MASSIFS.size()) desired = (int)CLUSTER_MASSIFS.size();

    // Indici delle montagne in ordine casuale
    std::vector<int> order(CLUSTER_MASSIFS.size());
    for (size_t i = 0; i < order.size(); i++) order[i] = (int)i;
    for (size_t i = order.size(); i > 1; i--) {
        size_t j = (size_t)(rng.f() * (float)i) % i;
        std::swap(order[i - 1], order[j]);
    }

    for (int idx : order) {
        if ((int)mountainCaves.size() >= desired) break;
        const Massif& m = CLUSTER_MASSIFS[idx];
        if (m.height < 24.0f) continue; // salto le colline verdi di raccordo
        float maxRadius = std::max(m.sx, m.sz);

        // Evito due grotte troppo vicine
        bool tooClose = false;
        for (const MountainCave& other : mountainCaves) {
            if (hypotf(m.x - other.center.x, m.z - other.center.y) < maxRadius * 4.0f) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) continue;

        // Punto piu' vicino sul sentiero principale
        float routeDist = 0.0f;
        Vector2 routePoint = closestPointOnPolyline(m.x, m.z, mainRoute, routeDist);

        // Direzione dal centro montagna verso il sentiero
        float dx = routePoint.x - m.x;
        float dz = routePoint.y - m.z;
        float len = std::max(0.001f, hypotf(dx, dz));
        float dirX = dx / len, dirZ = dz / len;

        // Ingresso alla base della montagna, sul lato del sentiero
        Vector2 entrance = { 0.0f, 0.0f };
        bool entranceOk = false;
        const float tryMults[3] = { 2.2f, 1.9f, 1.6f };
        for (float mult : tryMults) {
            float ex = m.x + dirX * maxRadius * mult;
            float ez = m.z + dirZ * maxRadius * mult;
            if (ex < 20.0f || ex > WORLD_X - 20.0f || ez < 20.0f || ez > WORLD_Z - 20.0f) continue;
            if (shapeMask[mapIdx((int)ex, (int)ez)] < 0.25f) continue;
            entrance = { ex, ez };
            entranceOk = true;
            break;
        }
        if (!entranceOk) continue;

        // Sentiero rosso in superficie dal sentiero principale all'ingresso:
        // controllo i punti con un'onda laterale, poi levigo con Catmull-Rom
        MountainCave cave;
        cave.rimIndex = idx;
        cave.center = { m.x, m.z };
        cave.entrance = entrance;

        Vector2 delta = { entrance.x - routePoint.x, entrance.y - routePoint.y };
        float pathLen = std::max(0.001f, hypotf(delta.x, delta.y));
        float perpX = -delta.y / pathLen, perpZ = delta.x / pathLen;
        int midCount = std::max(2, (int)(pathLen / 112.0f));
        float waves = rng.range(1.0f, 2.5f);
        float phase = rng.range(0.0f, 6.2831853f);
        float amp = rng.range(15.0f, 40.0f);

        std::vector<Vector2> ctrl;
        ctrl.push_back(routePoint);
        for (int i = 1; i < midCount; i++) {
            float t = (float)i / (float)midCount;
            float offs = sinf(t * 3.14159265f * waves + phase) * amp * sinf(t * 3.14159265f);
            ctrl.push_back({ routePoint.x + delta.x * t + perpX * offs,
                             routePoint.y + delta.y * t + perpZ * offs });
        }
        ctrl.push_back(entrance);

        // Levigatura con Catmull-Rom (stesso approccio degli altri sentieri)
        std::vector<Vector2> padded;
        padded.push_back(ctrl.front());
        padded.insert(padded.end(), ctrl.begin(), ctrl.end());
        padded.push_back(ctrl.back());
        for (size_t i = 1; i + 2 < padded.size(); i++) {
            for (int s = 1; s <= 8; s++) {
                Vector2 q = catmullRom(padded[i - 1], padded[i], padded[i + 1], padded[i + 2], s / 8.0f);
                if (q.x < 10.0f || q.x > WORLD_X - 10.0f || q.y < 10.0f || q.y > WORLD_Z - 10.0f) continue;
                cave.path.push_back(q);
            }
        }
        if (cave.path.empty()) continue;
        cave.path.push_back(entrance); // ultimo punto = ingresso della grotta
        mountainCaves.push_back(cave);
    }
}

// Genera sagoma, sentiero principale e diramazioni.
// outNodes restituisce i 4 nodi iniziali del sentiero.
static void generateShapeAndPath(uint32_t seed, std::vector<Vector2>& outNodes) {
    Rng rng = { seed ? seed : 1u };

    // Centro e orientamento della sagoma
    float cx  = BASE_X * 0.5f;
    float cz  = BASE_Z * 0.5f;
    float yaw = rng.range(-0.35f, 0.35f);

    // Lobi asimmetrici: stessa forma allungata di base, ma dimensioni,
    // posizioni e rotazioni variano a ogni mappa
    std::vector<Lobe> lobes = {
        { cx - BASE_X * 0.31f + rng.range(-35.0f, 35.0f), cz + rng.range(-60.0f, 60.0f),
          BASE_X * 0.14f * rng.range(0.85f, 1.15f), BASE_Z * 0.115f * rng.range(0.85f, 1.15f),
          yaw + 0.2f + rng.range(-0.15f, 0.15f) },
        { cx - BASE_X * 0.08f + rng.range(-30.0f, 30.0f), cz + rng.range(-45.0f, 45.0f),
          BASE_X * 0.25f * rng.range(0.85f, 1.15f), BASE_Z * 0.148f * rng.range(0.85f, 1.15f),
          yaw - 0.1f + rng.range(-0.15f, 0.15f) },
        { cx + BASE_X * 0.18f + rng.range(-30.0f, 30.0f), cz + rng.range(-55.0f, 55.0f),
          BASE_X * 0.23f * rng.range(0.85f, 1.15f), BASE_Z * 0.165f * rng.range(0.85f, 1.15f),
          yaw + 0.15f + rng.range(-0.15f, 0.15f) },
        { cx + BASE_X * 0.33f + rng.range(-35.0f, 35.0f), cz + rng.range(-35.0f, 35.0f),
          BASE_X * 0.135f * rng.range(0.85f, 1.15f), BASE_Z * 0.14f * rng.range(0.85f, 1.15f),
          yaw - 0.25f + rng.range(-0.15f, 0.15f) }
    };

    // Insenatura organica sul lato: posizione e forza variabili
    float indentX = cx + BASE_X * 0.05f + rng.range(-30.0f, 30.0f);
    float indentZ = cz + BASE_Z * 0.17f + rng.range(-25.0f, 25.0f);
    float indentStrength = rng.range(0.45f, 0.65f);

    // Calcolo della sagoma: massimo tra i lobi, meno l'insenatura
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            float best = 0.0f;
            float warpA = (fbm(x * 0.0056f, z * 0.0056f, seed + 17u) - 0.5f) * 130.0f;
            float warpB = (fbm(x * 0.018f, z * 0.018f, seed + 91u) - 0.5f) * 38.0f;

            for (const Lobe& l : lobes) {
                float dx = (float)x - l.x;
                float dz = (float)z - l.z;
                float ca = cosf(-l.angle), sa = sinf(-l.angle);
                float lx = dx * ca - dz * sa;
                float lz = dx * sa + dz * ca;

                float d = sqrtf((lx * lx) / (l.rx * l.rx) + (lz * lz) / (l.rz * l.rz));
                float dWarped = d + (warpA + warpB) / std::max(l.rx, l.rz);
                float m = 1.0f - smoothStep(0.76f, 1.04f, dWarped);
                best = std::max(best, m);
            }

            // Rientranza / insenatura organica sul lato
            float indent = expf(-powf(((float)x - indentX) / 120.0f, 2.0f)
                                -powf(((float)z - indentZ) / 66.0f, 2.0f));
            best = std::clamp(best - indent * indentStrength, 0.0f, 1.0f);

            shapeMask[mapIdx(x, z)] = best;
            pathMask[mapIdx(x, z)]  = 0.0f;
        }
    }

    // Nodi iniziali del sentiero principale (posizioni casuali attorno al centro)
    outNodes = {
        { cx - BASE_X * 0.30f + rng.range(-35.0f, 35.0f), cz + rng.range(-30.0f, 30.0f) },
        { cx - BASE_X * 0.10f + rng.range(-45.0f, 45.0f), cz + rng.range(-75.0f, 75.0f) },
        { cx + BASE_X * 0.12f + rng.range(-45.0f, 45.0f), cz + rng.range(-70.0f, 70.0f) },
        { cx + BASE_X * 0.31f + rng.range(-35.0f, 35.0f), cz + rng.range(-25.0f, 25.0f) }
    };

    // Percorso completo = sentiero originale + estensione curva
    std::vector<Vector2> route = outNodes;
    std::vector<Vector2> ctrl = { outNodes[2], outNodes[3] };

    // Estensione: stessi punti di base, spostati casualmente per ogni mappa
    for (const Vector2& basePoint : ROUTE_EXT_BASE) {
        ctrl.push_back({ basePoint.x + rng.range(-45.0f, 45.0f),
                         basePoint.y + rng.range(-45.0f, 45.0f) });
    }

    ctrl.push_back(ctrl.back());
    for (size_t i = 1; i + 2 < ctrl.size(); i++)
        for (int s = 1; s <= 12; s++)
            route.push_back(catmullRom(ctrl[i - 1], ctrl[i], ctrl[i + 1], ctrl[i + 2], s / 12.0f));

    // Copia del percorso per chi lo usa dopo (decorazioni lungo il sentiero)
    mainRouteGlobal = route;

    // Diramazioni: rami sinuosi generati dal percorso principale
    generateBranches(seed, route);

    // Terra attorno all'estensione e sotto le montagne
    // (coreMask conserva la sagoma originale, senza estensioni)
    coreMask = shapeMask;
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            float warp = (fbm(x * 0.0088f, z * 0.0088f, seed + 233u) - 0.5f) * 90.0f
                       + (fbm(x * 0.028f, z * 0.028f, seed + 311u) - 0.5f) * 26.0f;
            float minD = 1e9f;
            for (size_t i = 0; i + 1 < route.size(); i++)
                minD = std::min(minD, distToSegment2D((float)x, (float)z,
                                route[i].x, route[i].y, route[i + 1].x, route[i + 1].y));
            float m = 1.0f - smoothStep(58.0f, 98.0f, minD + warp);
            for (const Massif& k : MASSIFS) {
                float d = hypotf(x - k.x, z - k.z) + warp;
                m = std::max(m, 1.0f - smoothStep(k.sx * 1.25f, k.sx * 1.9f, d));
            }
            float& mask = shapeMask[mapIdx(x, z)];
            mask = std::max(mask, m);
        }
    }

    // Terra attorno alle diramazioni: margine piu' stretto del percorso principale
    for (const PathBranch& branch : branches) {
        addBranchTerrain(branch.points, seed);
    }

    const float pathHalfWidth = PATH_HALF_WIDTH;
    const float pathFeather   = PATH_FEATHER;

    // Sentiero principale: stessa formula di prima, su tutto il reticolo
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            float smask = shapeMask[mapIdx(x, z)];
            if (smask <= 0.01f) continue;

            // Punto piu' vicino sul sentiero: la larghezza dipende da quel punto
            float nearestDist = 0.0f;
            Vector2 nearest = closestPointOnPolyline((float)x, (float)z, route, nearestDist);
            float widthFactor = pathWidthFactor(nearest.x, nearest.y, seed);
            float halfWidth = pathHalfWidth * widthFactor;
            float feather = pathFeather * widthFactor;
            size_t idx = mapIdx(x, z);
            pathDistance[idx] = std::min(pathDistance[idx], nearestDist);
            float edgeNoise = (fbm((float)x * 0.025f, (float)z * 0.025f, seed + 123u) - 0.5f) * 12.0f
                            + (fbm((float)x * 0.07f,  (float)z * 0.07f,  seed + 321u) - 0.5f) * 5.0f;
            float p = 1.0f - smoothStep(halfWidth, halfWidth + feather, nearestDist + edgeNoise);
            pathMask[idx] = p * smask;
            float v = 1.0f - smoothStep(halfWidth + 4.0f, halfWidth + GREEN_SHOULDER_WIDTH, nearestDist);
            valleyMask[idx] = std::max(valleyMask[idx], v * smask);
        }
    }

    // Diramazioni: aggiungo il loro sentiero rosso al pathMask
    for (const PathBranch& branch : branches) {
        addPathMask(branch.points, BRANCH_PATH_HALF_WIDTH, 9.0f, seed);
    }

    // Gruppi di montagne gialle sul bordo e all'interno della zona verde
    generateMountainClusters(seed);

    // Grotte dentro alcune montagne: sentiero rosso verso l'ingresso
    generateMountainCaves(seed, route);

    // Terra e sentiero rosso per i percorsi verso le grotte montuose
    for (const MountainCave& cave : mountainCaves) {
        addBranchTerrain(cave.path, seed);
    }
    for (const MountainCave& cave : mountainCaves) {
        addPathMask(cave.path, BRANCH_PATH_HALF_WIDTH, 9.0f, seed);
    }
}

// ----------------------------------------------------------------------------
// FASE 2: Topologia (solo dentro la sagoma organica, niente sfondo quadrato)
// ----------------------------------------------------------------------------
static std::vector<HillPeak> peaks; // colline e guglie dell'ultima mappa

// Genera colline, guglie, altezze del terreno e blocchi dei voxel
static void generateTopology(uint32_t seed, const std::vector<Vector2>& nodes) {
    Rng rng = { seed ? (seed ^ 0x9e3779b9u) : 7u };
    peaks.clear();

    const float CELL = 110.0f; // dimensione della cella per lo spargimento dei picchi
    int baseCount = (int)ceilf((float)BASE_X / CELL);
    int cxCount = (int)ceilf((float)WORLD_X / CELL);
    int czCount = (int)ceilf((float)BASE_Z / CELL);
    Rng extRng = { seed + 4242u };

    // Sparge i picchi nelle celle, in base alla maschera e al sentiero
    auto scatter = [&](Rng& rng, const std::vector<float>& mask, int cxFrom, int cxTo) {
        for (int cz = 0; cz < czCount; cz++) {
            for (int cx = cxFrom; cx < cxTo; cx++) {
                float roll = rng.f();
                if (roll < 0.20f) continue;

                HillPeak p;
                p.x = (cx + 0.5f) * CELL + rng.range(-0.32f, 0.32f) * CELL;
                p.z = (cz + 0.5f) * CELL + rng.range(-0.32f, 0.32f) * CELL;

                int ix = std::clamp((int)p.x, 0, WORLD_X - 1);
                int iz = std::clamp((int)p.z, 0, WORLD_Z - 1);

                float sm = mask[mapIdx(ix, iz)];
                float pm = pathMask[mapIdx(ix, iz)];
                if (sm < 0.15f || pm > 0.45f) continue; // niente picchi sulla sagoma vuota o sul sentiero

                p.isSpire = (sm < 0.45f && roll > 0.84f); // guglia solo vicino ai bordi
                if (p.isSpire) {
                    p.sigma     = rng.range(20.0f, 32.0f);
                    p.amplitude = rng.range(12.0f, 19.0f);
                } else {
                    // Colline piu' piccole: niente cupole enormi con la cima piatta.
                    p.sigma     = rng.range(48.0f, 92.0f);
                    p.amplitude = rng.range(2.4f, 4.8f);
                }
                peaks.push_back(p);
            }
        }
    };
    scatter(rng, coreMask, 0, baseCount);           // colline sulla sagoma originale
    scatter(extRng, shapeMask, baseCount, cxCount); // colline sulle nuove terre

    // PASSAGGIO 1: altezze continue.
    // Il verde non e' piu' il pavimento rosso allargato: e' una spalla
    // rialzata, ondulata da rumore Perlin a piu' scale. Montagne e bordo
    // esterno aggiungono altezza sopra questa base; steepenYellow() rende
    // ripida solo la parte che supera la soglia gialla.
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            size_t idx = mapIdx(x, z);
            float smask = shapeMask[idx];
            if (smask <= 0.02f) {
                heightMap[idx] = 0;
                floatHeightMap[idx] = 0.0f;
                continue;
            }

            float smoothBell = 0.0f; // somma delle colline morbide
            float spireBell  = 0.0f; // altezza massima delle guglie

            for (const HillPeak& peak : peaks) {
                float dx = (float)x - peak.x;
                float dz = (float)z - peak.z;
                float cutoff = peak.sigma * 3.0f;
                if (fabsf(dx) > cutoff || fabsf(dz) > cutoff) continue;

                float g = peak.amplitude * expf(-(dx * dx + dz * dz) / (2.0f * peak.sigma * peak.sigma));
                if (peak.isSpire) {
                    float normG = g / std::max(0.001f, peak.amplitude);
                    spireBell = std::max(spireBell, peak.amplitude * powf(normG, 1.55f));
                } else {
                    smoothBell += g;
                }
            }

            float pmask = pathMask[idx];
            float valley = valleyMask[idx];
            float distToPath = std::min(pathDistance[idx], 999.0f);
            float shoulder = std::clamp(1.0f - valley, 0.0f, 1.0f);
            float shoulderCurve = powf(shoulder, 0.82f); // sale presto, poi si distende
            float redCore = smoothStep(0.30f, 0.62f, pmask);
            float softEdge = smoothStep(0.02f, 0.30f, smask);

            // Le montagne non devono schiacciare il percorso: vicino al rosso
            // il loro contributo viene ridotto, poi torna pieno sulla spalla.
            float pathShield = 0.05f + 0.95f * smoothStep(55.0f, 150.0f, distToPath);
            float rimShield  = 0.08f + 0.92f * smoothStep(45.0f, 130.0f, distToPath);

            // Domain warp leggero: rompe le direzioni regolari del rumore.
            float warpX = fbmPerlin(x * 0.0038f, z * 0.0038f, seed + 1201u, 3) * 58.0f;
            float warpZ = fbmPerlin(x * 0.0038f, z * 0.0038f, seed + 1301u, 3) * 58.0f;
            float broad  = fbmPerlin((x + warpX) * 0.0045f, (z + warpZ) * 0.0045f, seed + 909u, 4);
            float medium = fbmPerlin((x - warpZ * 0.35f) * 0.013f,
                                     (z + warpX * 0.35f) * 0.013f, seed + 1013u, 4);
            float detail = fbmPerlin(x * 0.038f, z * 0.038f, seed + 1117u, 3);
            float rolling = broad * 1.90f + medium * 0.85f + detail * 0.28f;

            // Anche il rosso sale e scende dolcemente lungo il percorso:
            // niente pavimento unico piatto per tutta la mappa.
            float floorH = 3.2f
                + fbmPerlin(x * 0.0028f, z * 0.0028f, seed + 733u, 3) * 1.05f
                + fbmPerlin(x * 0.018f,  z * 0.018f,  seed + 911u, 3) * 0.26f;

            float toe = smoothStep(0.3f, 3.5f, smoothBell);
            float greenBase = floorH + GREEN_MIN_RISE + 1.0f * shoulderCurve
                + rolling * (0.30f + 0.70f * shoulderCurve)
                + smoothBell * toe * (0.35f + 0.65f * softEdge);

            // Il solo verde resta sotto la soglia gialla. Il soft-cap evita
            // anche un altopiano piatto quando colline e rumore si sommano.
            if (greenBase > 15.2f) greenBase = 15.2f + (greenBase - 15.2f) * 0.18f;
            float h = greenBase;

            // Guglie vicino al bordo: candidate a diventare barriera gialla.
            if (smask < 0.62f && spireBell > 0.0f) {
                float spireH = floorH + spireBell * (1.0f - redCore) * pathShield
                    * (0.35f + 0.65f * softEdge);
                h = std::max(h, spireH);
            }

            // Montagne: warp e creste piu' contenuti di prima, cosi' il
            // profilo resta leggibile e la ripidita' arriva dalla soglia
            // gialla, non da salti casuali del rumore.
            float wx = x + fbmPerlin(x * 0.010f, z * 0.010f, seed + 401u, 3) * 30.0f;
            float wz = z + fbmPerlin(x * 0.010f, z * 0.010f, seed + 503u, 3) * 30.0f;
            float massif = 0.0f;
            auto applyMassif = [&](const Massif& k) {
                float dx = wx - k.x, dz = wz - k.z;
                float limit = 3.0f * std::max(k.sx, k.sz) + 35.0f;
                if (fabsf(dx) > limit || fabsf(dz) > limit) return;
                float ca = cosf(k.angle), sa = sinf(k.angle);
                float u = (dx * ca + dz * sa) / k.sx;
                float v = (dz * ca - dx * sa) / k.sz;
                massif = std::max(massif, k.height * expf(-0.5f * (u * u + v * v)));
            };
            for (const Massif& k : MASSIFS) applyMassif(k);
            for (const Massif& k : CLUSTER_MASSIFS) applyMassif(k);
            float ridge = 0.94f + 0.12f * fbmPerlin(x * 0.020f, z * 0.020f, seed + 607u, 3);
            h += massif * ridge * (1.0f - redCore) * pathShield * (0.35f + 0.65f * softEdge);

            // Bordo della mappa: prima del void il terreno sale in una
            // fascia gialla. Il percorso rosso e' protetto da rimShield,
            // quindi un ramo puo' avvicinarsi al bordo senza essere murato.
            float rimFactor = 1.0f - smoothStep(0.08f, 0.42f, smask);
            float rimHeight = powf(rimFactor, 2.0f) * 15.0f;
            h += rimHeight * (1.0f - redCore) * rimShield;

            // Solo il nucleo rosso viene portato al pavimento del percorso.
            // La vecchia valleyMask non appiattisce piu' il verde circostante.
            h = h * (1.0f - redCore) + floorH * redCore;

            // Spawn/nodi: piccola area comoda, non una piazza piatta enorme.
            for (const Vector2& n : nodes) {
                float d = hypotf((float)x - n.x, (float)z - n.y);
                if (d < 28.0f) {
                    float localBlend = (1.0f - smoothStep(10.0f, 28.0f, d)) * redCore;
                    h = h * (1.0f - localBlend) + floorH * localBlend;
                }
            }

            // Inviluppo di percorribilita' attorno al percorso: la quota
            // puo' salire solo gradualmente allontanandosi dal rosso.
            // Impedisce che una montagna o il bordo creino un anello
            // giallo subito attorno al sentiero, intrappolando il player.
            float pathEnvelope = floorH + 1.6f + distToPath * 0.18f;
            if (h > pathEnvelope) h = pathEnvelope + (h - pathEnvelope) * 0.12f;

            h = steepenYellow(h);
            if (h > 84.0f) h = 84.0f + (h - 84.0f) * 0.22f; // cime alte, non tagliate piatte
            floatHeightMap[idx] = std::clamp(h * HEIGHT_SCALE, 1.0f,
                                             (float)(WORLD_Y - 2 - WORLD_Y_OFFSET));
        }
    }

    // PASSAGGIO 2: limite di pendenza del verde.
    // Non uso un rilassamento iterativo lento: calcolo direttamente
    // l'inviluppo di Lipschitz delle altezze. In pratica ogni cella verde
    // viene abbassata finche' la salita dal rosso e dalle valli vicine non
    // supera GREEN_MAX_SLOPE_VOXELS per cella. Poi un inviluppo inferiore
    // rialza la fascia prima del giallo, creando la rampa di ingresso alla
    // barriera. Il giallo resta ripido e il rosso resta ancorato.
    auto isAnchoredPath = [&](size_t idx) {
        return pathMask[idx] > 0.58f;
    };
    auto isYellowBarrier = [&](size_t idx) {
        return floatHeightMap[idx] > (float)YELLOW_START_VOXELS && pathMask[idx] <= 0.52f;
    };

    auto upperEnvelopePass = [&]() {
        // Passata in avanti: propagazione da sinistra/alto.
        for (int x = 0; x < WORLD_X; x++) {
            for (int z = 0; z < WORLD_Z; z++) {
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] <= 0.02f || isAnchoredPath(idx) || isYellowBarrier(idx)) continue;
                float limit = floatHeightMap[idx];
                if (x > 0) {
                    size_t nIdx = mapIdx(x - 1, z);
                    if (shapeMask[nIdx] > 0.02f && !isYellowBarrier(nIdx))
                        limit = std::min(limit, floatHeightMap[nIdx] + GREEN_MAX_SLOPE_VOXELS);
                }
                if (z > 0) {
                    size_t nIdx = mapIdx(x, z - 1);
                    if (shapeMask[nIdx] > 0.02f && !isYellowBarrier(nIdx))
                        limit = std::min(limit, floatHeightMap[nIdx] + GREEN_MAX_SLOPE_VOXELS);
                }
                floatHeightMap[idx] = limit;
            }
        }
        // Passata indietro: propagazione da destra/basso.
        for (int x = WORLD_X - 1; x >= 0; x--) {
            for (int z = WORLD_Z - 1; z >= 0; z--) {
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] <= 0.02f || isAnchoredPath(idx) || isYellowBarrier(idx)) continue;
                float limit = floatHeightMap[idx];
                if (x + 1 < WORLD_X) {
                    size_t nIdx = mapIdx(x + 1, z);
                    if (shapeMask[nIdx] > 0.02f && !isYellowBarrier(nIdx))
                        limit = std::min(limit, floatHeightMap[nIdx] + GREEN_MAX_SLOPE_VOXELS);
                }
                if (z + 1 < WORLD_Z) {
                    size_t nIdx = mapIdx(x, z + 1);
                    if (shapeMask[nIdx] > 0.02f && !isYellowBarrier(nIdx))
                        limit = std::min(limit, floatHeightMap[nIdx] + GREEN_MAX_SLOPE_VOXELS);
                }
                floatHeightMap[idx] = limit;
            }
        }
    };

    auto lowerEnvelopePass = [&]() {
        auto neighborValue = [&](size_t nIdx) {
            return isYellowBarrier(nIdx) ? (float)YELLOW_START_VOXELS : floatHeightMap[nIdx];
        };
        for (int x = 0; x < WORLD_X; x++) {
            for (int z = 0; z < WORLD_Z; z++) {
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] <= 0.02f || isAnchoredPath(idx) || isYellowBarrier(idx)) continue;
                float limit = floatHeightMap[idx];
                if (x > 0) {
                    size_t nIdx = mapIdx(x - 1, z);
                    if (shapeMask[nIdx] > 0.02f)
                        limit = std::max(limit, neighborValue(nIdx) - GREEN_MAX_SLOPE_VOXELS);
                }
                if (z > 0) {
                    size_t nIdx = mapIdx(x, z - 1);
                    if (shapeMask[nIdx] > 0.02f)
                        limit = std::max(limit, neighborValue(nIdx) - GREEN_MAX_SLOPE_VOXELS);
                }
                floatHeightMap[idx] = std::min(limit, (float)YELLOW_START_VOXELS - 0.01f);
            }
        }
        for (int x = WORLD_X - 1; x >= 0; x--) {
            for (int z = WORLD_Z - 1; z >= 0; z--) {
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] <= 0.02f || isAnchoredPath(idx) || isYellowBarrier(idx)) continue;
                float limit = floatHeightMap[idx];
                if (x + 1 < WORLD_X) {
                    size_t nIdx = mapIdx(x + 1, z);
                    if (shapeMask[nIdx] > 0.02f)
                        limit = std::max(limit, neighborValue(nIdx) - GREEN_MAX_SLOPE_VOXELS);
                }
                if (z + 1 < WORLD_Z) {
                    size_t nIdx = mapIdx(x, z + 1);
                    if (shapeMask[nIdx] > 0.02f)
                        limit = std::max(limit, neighborValue(nIdx) - GREEN_MAX_SLOPE_VOXELS);
                }
                floatHeightMap[idx] = std::min(limit, (float)YELLOW_START_VOXELS - 0.01f);
            }
        }
    };

    upperEnvelopePass(); // salita dal rosso/valli mai troppo ripida
    lowerEnvelopePass(); // rampa fluida fino all'inizio del giallo
    upperEnvelopePass(); // in caso di conflitto vince la percorribilita' dal rosso

    // PASSAGGIO 3: quantizzazione, colore per zona/pendenza e voxel.
    // Giallo non significa piu' soltanto "molto alto": una superficie ripida
    // diventa gialla anche se parte bassa, cosi' il colore comunica subito
    // dove il player si fermera'.
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            size_t idx = mapIdx(x, z);
            float smask = shapeMask[idx];
            if (smask <= 0.02f) continue;

            float pmask = pathMask[idx];
            int ih = (int)floorf(std::clamp(floatHeightMap[idx], 1.0f,
                                             (float)(WORLD_Y - 2 - WORLD_Y_OFFSET)) + 0.5f);
            heightMap[idx] = ih + WORLD_Y_OFFSET;

            float localSlope = 0.0f;
            const int dirs[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
            for (const auto& dir : dirs) {
                int nx = x + dir[0], nz = z + dir[1];
                if (nx < 0 || nx >= WORLD_X || nz < 0 || nz >= WORLD_Z ||
                    shapeMask[mapIdx(nx, nz)] <= 0.02f) {
                    if (pmask <= 0.52f) localSlope = std::max(localSlope, (float)ih);
                } else {
                    localSlope = std::max(localSlope,
                        fabsf(floatHeightMap[idx] - floatHeightMap[mapIdx(nx, nz)]));
                }
            }

            int baseY = WORLD_Y_OFFSET + (int)floorf((1.0f - smask) * 8.0f);
            int topY = ih + WORLD_Y_OFFSET;
            for (int y = baseY; y <= topY; y++) {
                uint8_t id = WALL;
                if (y == topY) {
                    if (pmask > 0.52f) id = PLAIN;
                    else if (ih >= YELLOW_START_VOXELS || localSlope > YELLOW_SLOPE_VOXELS) id = PEAK;
                    else id = SLOPE;
                }
                gridData[gridIdx(x, y, z)] = id;
            }
        }
    }
}
// ----------------------------------------------------------------------------
// FASE 3: Caverne scavate in gridData
// ----------------------------------------------------------------------------

// Caverne lungo i nodi del sentiero principale (stessa regola di sempre)
static void carveCaverns(const std::vector<Vector2>& nodes) {
    for (size_t i = 0; i + 1 < nodes.size(); i++) {
        float ax = nodes[i].x,     az = nodes[i].y;
        float bx = nodes[i + 1].x, bz = nodes[i + 1].y;
        float len = hypotf(bx - ax, bz - az);
        int steps = std::max(1, (int)ceilf(len * 0.25f));

        for (int s = 0; s <= steps; s++) {
            float t = (float)s / (float)steps;
            float px = ax + (bx - ax) * t;
            float pz = az + (bz - az) * t;

            int ix = std::clamp((int)px, 0, WORLD_X - 1);
            int iz = std::clamp((int)pz, 0, WORLD_Z - 1);
            if (shapeMask[mapIdx(ix, iz)] < 0.35f) continue;

            int floorY = std::max(6, heightMap[mapIdx(ix, iz)] - 14);
            int radius = 10;

            // Scavo sferico lungo il sentiero
            for (int dx = -radius; dx <= radius; dx++) {
                for (int dz = -radius; dz <= radius; dz++) {
                    for (int dy = -6; dy <= 6; dy++) {
                        if (dx * dx + dy * dy + dz * dz <= radius * radius) {
                            int x = ix + dx, y = floorY + dy, z = iz + dz;
                            if (inWorld(x, y, z) && y < heightMap[mapIdx(x, z)] - 4) {
                                gridData[gridIdx(x, y, z)] = AIR;
                            }
                        }
                    }
                }
            }
        }
    }

    for (auto& ch : chunks) ch.isDirty = true;
}

// Scava le grotte finali dei rami:
// galleria sotto l'ultimo tratto del ramo, camera finale e apertura in superficie.
static void carveBranchCaves() {
    for (const PathBranch& branch : branches) {
        if (!branch.endsInCave || branch.points.empty()) continue;

        // 1) Galleria: scavo sferico lungo l'ultimo tratto del ramo
        int firstPoint = std::max(0, (int)branch.points.size() - 26);
        for (int i = firstPoint; i < (int)branch.points.size(); i++) {
            int ix = std::clamp((int)branch.points[i].x, 0, WORLD_X - 1);
            int iz = std::clamp((int)branch.points[i].y, 0, WORLD_Z - 1);
            if (shapeMask[mapIdx(ix, iz)] < 0.35f) continue;

            int floorY = std::max(6, heightMap[mapIdx(ix, iz)] - 14);
            int radius = 12;

            for (int dx = -radius; dx <= radius; dx++) {
                for (int dz = -radius; dz <= radius; dz++) {
                    for (int dy = -6; dy <= 6; dy++) {
                        if (dx * dx + dy * dy + dz * dz > radius * radius) continue;
                        int x = ix + dx, y = floorY + dy, z = iz + dz;
                        if (inWorld(x, y, z) && y < heightMap[mapIdx(x, z)] - 4) {
                            gridData[gridIdx(x, y, z)] = AIR;
                        }
                    }
                }
            }
        }

        // 2) Camera finale sotto la fine del ramo (resta chiusa sotto terra:
        //    niente pozzi circolari visibili sulla superficie rossa)
        int ex = std::clamp((int)branch.points.back().x, 0, WORLD_X - 1);
        int ez = std::clamp((int)branch.points.back().y, 0, WORLD_Z - 1);
        int surfaceY = heightMap[mapIdx(ex, ez)];
        int chamberY = std::max(6, surfaceY - 14);
        int chamberRadius = 14;

        for (int dx = -chamberRadius; dx <= chamberRadius; dx++) {
            for (int dz = -chamberRadius; dz <= chamberRadius; dz++) {
                for (int dy = -chamberRadius; dy <= chamberRadius; dy++) {
                    if (dx * dx + dy * dy + dz * dz > chamberRadius * chamberRadius) continue;
                    int x = ex + dx, y = chamberY + dy, z = ez + dz;
                    if (!inWorld(x, y, z)) continue;
                    // Non scavo la superficie: l'apertura e' gestita dal pozzo qui sotto
                    if (y < heightMap[mapIdx(x, z)] - 4) {
                        gridData[gridIdx(x, y, z)] = AIR;
                    }
                }
            }
        }

        // 3) Nessuna apertura in superficie: il ramo finisce come vicolo cieco.
    }

    for (auto& ch : chunks) ch.isDirty = true;
}

// Scava le grotte dentro le montagne: tunnel in salita dall'ingresso
// fino a una camera interna, con pavimento rosso (sentiero che sale in grotta).
static void carveMountainCaves() {
    for (const MountainCave& cave : mountainCaves) {
        int ex = std::clamp((int)cave.entrance.x, 0, WORLD_X - 1);
        int ez = std::clamp((int)cave.entrance.y, 0, WORLD_Z - 1);
        int cx = std::clamp((int)cave.center.x, 0, WORLD_X - 1);
        int cz = std::clamp((int)cave.center.y, 0, WORLD_Z - 1);

        int entranceY = heightMap[mapIdx(ex, ez)];
        int mountainTopY = heightMap[mapIdx(cx, cz)];

        // Camera interna grande sotto la cima della montagna
        int chamberRadius = 18;
        int chamberY = (int)floorf(mountainTopY * 0.55f);
        chamberY = std::min(chamberY, mountainTopY - chamberRadius - 6);
        chamberY = std::max(chamberY, 10);
        if (mountainTopY - chamberY < 8) continue; // montagna troppo bassa

        // Partenza del tunnel: poco sotto la superficie dell'ingresso
        int startY = std::max(4, entranceY - 2);
        if (chamberY <= startY) continue; // serve una salita verso l'interno

        // Dimensioni di bocca, galleria e camera (scalate col nuovo voxel)
        const int mouthRadius = 14;             // bocca grande sul fianco della montagna
        const float tunnelRadius = 9.2f;        // galleria piu' larga
        const float tunnelR2 = tunnelRadius * tunnelRadius;
        const float chamberR2 = (float)(chamberRadius * chamberRadius);

        // Linea retta (in 3D) dall'ingresso al centro della camera
        float distXZ = hypotf((float)(cx - ex), (float)(cz - ez));
        int steps = std::max(8, (int)ceilf(distXZ / 4.0f));

        // Riquadro che contiene tutto lo scavo di questa grotta
        const int caveMarginXZ = 36;
        const int caveMarginY  = 30;
        int minX = std::max(0, std::min(ex, cx) - caveMarginXZ);
        int maxX = std::min(WORLD_X - 1, std::max(ex, cx) + caveMarginXZ);
        int minZ = std::max(0, std::min(ez, cz) - caveMarginXZ);
        int maxZ = std::min(WORLD_Z - 1, std::max(ez, cz) + caveMarginXZ);
        int minY = std::max(0, std::min(startY, chamberY) - caveMarginY);
        int maxY = std::min(WORLD_Y - 1, std::max(startY, chamberY) + caveMarginY);
        int sizeX = maxX - minX + 1;
        int sizeY = maxY - minY + 1;
        int sizeZ = maxZ - minZ + 1;
        std::vector<uint8_t> carved(static_cast<size_t>(sizeX) * sizeY * sizeZ, 0);

        // Scava una cella e la segna come scavata da questa grotta
        auto carveAir = [&](int x, int y, int z) {
            if (!inWorld(x, y, z)) return;
            if (x < minX || x > maxX || y < minY || y > maxY || z < minZ || z > maxZ) return;
            gridData[gridIdx(x, y, z)] = AIR;
            size_t idx = ((size_t)(x - minX) * sizeY + (size_t)(y - minY)) * sizeZ + (size_t)(z - minZ);
            carved[idx] = 1;
        };

        // 0) Bocca irregolare: volume deformato dal rumore (niente sfera perfetta),
        //    cosi' l'apertura nella montagna non e' un cerchio regolare
        int mouthY = startY + 6;
        int mouthBox = (int)ceilf(mouthRadius * 1.3f);
        for (int dx = -mouthBox; dx <= mouthBox; dx++) {
            for (int dy = -mouthBox; dy <= mouthBox; dy++) {
                for (int dz = -mouthBox; dz <= mouthBox; dz++) {
                    // Raggi locali variabili con rumore continuo
                    float worldX = (float)(ex + dx);
                    float worldZ = (float)(ez + dz);
                    float worldY = (float)(mouthY + dy);
                    float noiseA = valueNoise(worldX * 0.10f, worldZ * 0.10f, 7711u);
                    float noiseB = valueNoise(worldX * 0.08f + 31.0f, worldY * 0.08f, 991u);
                    float localRx = mouthRadius * (0.70f + 0.55f * noiseA);
                    float localRy = mouthRadius * (0.65f + 0.55f * noiseB);
                    float localRz = mouthRadius * (0.70f + 0.55f * noiseA);
                    float normX = (float)dx / localRx;
                    float normY = (float)dy / localRy;
                    float normZ = (float)dz / localRz;
                    if (normX * normX + normY * normY + normZ * normZ > 1.0f) continue;
                    carveAir(ex + dx, mouthY + dy, ez + dz);
                }
            }
        }

        // 1) Galleria in salita: sfere lungo la linea ingresso -> camera
        for (int s = 0; s <= steps; s++) {
            float t = (float)s / (float)steps;
            float px = (float)ex + ((float)cx - (float)ex) * t;
            float pz = (float)ez + ((float)cz - (float)ez) * t;
            float py = (float)startY + ((float)chamberY - (float)startY) * t;
            int ix = (int)floorf(px + 0.5f);
            int iz = (int)floorf(pz + 0.5f);
            int iy = (int)floorf(py + 0.5f);
            int box = (int)ceilf(tunnelRadius);
            for (int dx = -box; dx <= box; dx++) {
                for (int dy = -box; dy <= box; dy++) {
                    for (int dz = -box; dz <= box; dz++) {
                        if ((float)(dx * dx + dy * dy + dz * dz) > tunnelR2) continue;
                        carveAir(ix + dx, iy + dy, iz + dz);
                    }
                }
            }
        }

        // 2) Camera finale dentro la montagna
        for (int dx = -chamberRadius; dx <= chamberRadius; dx++) {
            for (int dy = -chamberRadius; dy <= chamberRadius; dy++) {
                for (int dz = -chamberRadius; dz <= chamberRadius; dz++) {
                    if ((float)(dx * dx + dy * dy + dz * dz) > chamberR2) continue;
                    carveAir(cx + dx, chamberY + dy, cz + dz);
                }
            }
        }

        // 3) Pavimento rosso: per ogni colonna scavata, il blocco solido
        //    subito sotto l'aria diventa PLAIN (sentiero rosso che sale in grotta)
        for (int x = minX; x <= maxX; x++) {
            for (int z = minZ; z <= maxZ; z++) {
                int lowestY = -1;
                for (int y = minY; y <= maxY; y++) {
                    size_t idx = ((size_t)(x - minX) * sizeY + (size_t)(y - minY)) * sizeZ + (size_t)(z - minZ);
                    if (carved[idx]) { lowestY = y; break; }
                }
                if (lowestY < 1) continue;
                int floorY = lowestY - 1;
                if (inWorld(x, floorY, z) && gridData[gridIdx(x, floorY, z)] != AIR) {
                    gridData[gridIdx(x, floorY, z)] = PLAIN;
                }
            }
        }
    }

    for (auto& ch : chunks) ch.isDirty = true;
}

// Picchi rocciosi decorativi nel void.
// Non entrano in heightMap: il player non puo' salirci e non alterano
// percorso, collisioni o percentuali della terra giocabile. La loro base
// parte da y=0, sotto la nebbia; solo la parte alta emerge dal gradiente.
static void generateVoidPeaks(uint32_t seed) {
    Rng rng = { seed ? (seed ^ 0x51ed270bu) : 97u };
    std::vector<Vector2> centers;
    centers.reserve(VOID_PEAK_COUNT);

    auto nearestLandDistance = [&](float px, float pz) {
        float best = 1e9f;
        int x0 = std::max(0, (int)px - 208);
        int x1 = std::min(WORLD_X - 1, (int)px + 208);
        int z0 = std::max(0, (int)pz - 208);
        int z1 = std::min(WORLD_Z - 1, (int)pz + 208);
        for (int x = x0; x <= x1; x += 8) {
            for (int z = z0; z <= z1; z += 8) {
                if (shapeMask[mapIdx(x, z)] <= 0.02f) continue;
                best = std::min(best, hypotf(px - (float)x, pz - (float)z));
            }
        }
        return best;
    };

    auto carvePeak = [&](float cx, float cz, float radius, float peakHeight, float exponent) {
        float phase = rng.range(0.0f, 6.2831853f);
        int extent = (int)ceilf(radius * 1.45f);
        int x0 = std::max(0, (int)floorf(cx) - extent);
        int x1 = std::min(WORLD_X - 1, (int)ceilf(cx) + extent);
        int z0 = std::max(0, (int)floorf(cz) - extent);
        int z1 = std::min(WORLD_Z - 1, (int)ceilf(cz) + extent);

        for (int x = x0; x <= x1; x++) {
            for (int z = z0; z <= z1; z++) {
                if (shapeMask[mapIdx(x, z)] > 0.02f) continue; // mai sopra la terra giocabile
                float dx = (float)x - cx;
                float dz = (float)z - cz;
                float dist = hypotf(dx, dz);
                float angle = atan2f(dz, dx);

                // Raggio irregolare ma continuo: creste radiali matematiche,
                // senza texture e senza coni perfettamente circolari.
                float radialNoise = 0.78f
                    + 0.16f * sinf(angle * 3.0f + phase)
                    + 0.10f * sinf(angle * 7.0f - phase * 1.7f)
                    + 0.14f * fbmPerlin(cosf(angle) * 1.8f + phase,
                                        sinf(angle) * 1.8f - phase, seed + 2711u, 3);
                float normalized = dist / std::max(1.0f, radius * radialNoise);
                if (normalized >= 1.0f) continue;

                float profile = powf(1.0f - normalized, exponent);
                float ridgeNoise = fbmPerlin(x * 0.055f, z * 0.055f, seed + 2811u, 3);
                int columnHeight = (int)floorf(peakHeight * profile
                    + ridgeNoise * 5.0f * profile + 0.5f);
                if (columnHeight < 2) continue;
                columnHeight = std::min(columnHeight, WORLD_Y - 2);

                for (int y = 0; y <= columnHeight; y++) {
                    gridData[gridIdx(x, y, z)] = (y == columnHeight) ? VOID_PEAK : VOID_ROCK;
                }
            }
        }
    };

    int attempts = 0;
    while ((int)centers.size() < VOID_PEAK_COUNT && attempts < VOID_PEAK_COUNT * 80) {
        attempts++;
        float cx = rng.range(35.0f, (float)WORLD_X - 35.0f);
        float cz = rng.range(35.0f, (float)WORLD_Z - 35.0f);
        if (shapeMask[mapIdx((int)cx, (int)cz)] > 0.02f) continue;

        float landDist = nearestLandDistance(cx, cz);
        if (landDist < 38.0f || landDist > 205.0f) continue;

        bool tooClose = false;
        for (const Vector2& other : centers) {
            if (hypotf(cx - other.x, cz - other.y) < 72.0f) { tooClose = true; break; }
        }
        if (tooClose) continue;

        centers.push_back({ cx, cz });
        float radius = rng.range(14.0f, 36.0f);
        float peakHeight = (rng.f() < 0.18f) ? rng.range(72.0f, 94.0f)
                                             : rng.range(36.0f, 72.0f);
        float exponent = rng.range(1.15f, 1.95f);
        carvePeak(cx, cz, radius, peakHeight, exponent);

        // Satellite piu' basso vicino ad alcuni picchi: gruppi rocciosi
        // simili a quelli sullo sfondo della foto, non picchi isolati uguali.
        if (rng.f() < 0.38f) {
            float angle = rng.range(0.0f, 6.2831853f);
            float offset = radius * rng.range(1.05f, 1.55f);
            float sx = cx + cosf(angle) * offset;
            float sz = cz + sinf(angle) * offset;
            if (sx > 25.0f && sx < WORLD_X - 25.0f && sz > 25.0f && sz < WORLD_Z - 25.0f &&
                shapeMask[mapIdx((int)sx, (int)sz)] <= 0.02f) {
                carvePeak(sx, sz, radius * rng.range(0.45f, 0.75f),
                          peakHeight * rng.range(0.42f, 0.72f), exponent);
            }
        }
    }

    for (auto& ch : chunks) ch.isDirty = true;
}

// ----------------------------------------------------------------------------
// FASI A-B-C: palette materiali, biomi, piazzamento decorazioni
// ----------------------------------------------------------------------------

// Hash deterministico 3D: variazione colore e scelte stabili per voxel
static inline float hash3D(int x, int y, int z, uint32_t seed) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u
               + (uint32_t)z * 2246822519u + seed * 3266489917u;
    h ^= h >> 15; h *= 0x846ca68bu;
    h ^= h >> 13; h *= 0x7feb352du;
    h ^= h >> 16;
    return (float)(h & 0xffffffu) / 16777216.0f;
}

// True se il blocco emette luce (cristalli, lava, lanterne, portale, finestre, funghi)
static inline bool isEmissiveBlock(uint8_t id) {
    switch (id) {
        case CRYSTAL_CYAN: case CRYSTAL_PURPLE: case CRYSTAL_BLUE: case LAVA:
        case LANTERN: case PORTAL: case PORTAL_CORE: case MUSHROOM_GLOW:
        case WINDOW_GLOW: case WINDOW_AMBER: case WINDOW_CORE: case EMBER: return true;
        default: return false;
    }
}

// Colori base della palette artistica dei materiali decorativi
static Color artisticPalette(uint8_t id) {
    switch (id) {
        case PATH_DIRT:       return Color{ 148, 110, 70, 255 };
        case PATH_STONE:      return Color{ 162, 146, 120, 255 };
        case GRASS:           return Color{ 62, 128, 52, 255 };
        case GRASS_DARK:      return Color{ 42, 96, 44, 255 };
        case MOSS:            return Color{ 78, 128, 58, 255 };
        case ROCK:            return Color{ 128, 116, 104, 255 };
        case ROCK_DARK:       return Color{ 82, 72, 72, 255 };
        case CLIFF:           return Color{ 146, 98, 70, 255 };
        case WOOD:            return Color{ 128, 84, 46, 255 };
        case WOOD_DARK:       return Color{ 78, 50, 30, 255 };
        case LEAVES:          return Color{ 52, 124, 48, 255 };
        case LEAVES_DARK:     return Color{ 30, 82, 38, 255 };
        case LEAVES_LIGHT:    return Color{ 96, 162, 62, 255 };
        case LEAVES_PINK:     return Color{ 214, 112, 156, 255 };
        case LEAVES_PINK_LIGHT: return Color{ 248, 180, 204, 255 };
        case LEAVES_PINK_DARK:  return Color{ 196, 96, 140, 255 };
        case FLOWER_RED:      return Color{ 214, 64, 62, 255 };
        case FLOWER_YELLOW:   return Color{ 240, 206, 74, 255 };
        case FLOWER_WHITE:    return Color{ 236, 236, 228, 255 };
        case CRYSTAL_CYAN:    return Color{ 86, 224, 224, 255 };
        case CRYSTAL_PURPLE:  return Color{ 168, 92, 232, 255 };
        case CRYSTAL_BLUE:    return Color{ 96, 180, 248, 255 };
        case LAVA:            return Color{ 240, 110, 36, 255 };
        case WATER:           return Color{ 38, 122, 168, 255 };
        case LANTERN:         return Color{ 255, 214, 124, 255 };
        case PORTAL:          return Color{ 164, 76, 238, 255 };
        case ROOF_RED:        return Color{ 176, 54, 44, 255 };
        case FABRIC_RED:      return Color{ 200, 58, 54, 255 };
        case FABRIC_WHITE:    return Color{ 232, 226, 214, 255 };
        case METAL_DARK:      return Color{ 78, 82, 92, 255 };
        case GRASS_TUFT:      return Color{ 92, 156, 58, 255 };
        case VINE:            return Color{ 54, 112, 52, 255 };
        case FARM_SOIL:       return Color{ 104, 74, 50, 255 };
        case CROP:            return Color{ 190, 168, 68, 255 };
        case MUSHROOM_GLOW:   return Color{ 120, 224, 196, 255 };
        case WINDOW_GLOW:     return Color{ 255, 190, 96, 255 };
        case WINDOW_AMBER:    return Color{ 255, 154, 52, 255 };
        case WINDOW_CORE:     return Color{ 255, 232, 164, 255 };
        case PORTAL_CORE:     return Color{ 226, 170, 255, 255 };
        case CLOUD:           return Color{ 246, 248, 255, 255 };
        case BANNER_PURPLE:   return Color{ 66, 30, 108, 255 };
        case BANNER_GOLD:     return Color{ 198, 142, 52, 255 };
        case CLOUD_SOFT:      return Color{ 188, 194, 224, 255 };
        case WATERFALL:       return Color{ 92, 196, 238, 255 };
        case LEAVES_VOID:     return Color{ 30, 88, 48, 255 };
        case LEAVES_VOID_PINK:return Color{ 164, 70, 108, 255 };
        case SNOW:            return Color{ 238, 246, 255, 255 };
        case PRODUCE_RED:     return Color{ 206, 72, 52, 255 };
        case PRODUCE_YELLOW:  return Color{ 238, 196, 64, 255 };
        case PLASTER:         return Color{ 238, 214, 172, 255 };
        case STONE_BRICK:     return Color{ 142, 132, 122, 255 };
        case GLASS:           return Color{ 150, 214, 226, 255 };
        case ROOF_DARK:       return Color{ 104, 52, 48, 255 };
        case CLOTH_BLUE:      return Color{ 38, 58, 122, 255 };
        case HAY:             return Color{ 214, 178, 84, 255 };
        case CLAY:            return Color{ 176, 102, 70, 255 };
        case FLOWER_PURPLE:   return Color{ 150, 92, 210, 255 };
        case FLOWER_PINK:     return Color{ 238, 132, 182, 255 };
        case WATER_DEEP:      return Color{ 18, 66, 118, 255 };
        case WATER_FOAM:      return Color{ 226, 244, 248, 255 };
        case SAND:            return Color{ 210, 182, 130, 255 };
        case WOOD_LIGHT:      return Color{ 168, 118, 68, 255 };
        case WOOD_WEATHERED:  return Color{ 118, 96, 74, 255 };
        case ROPE:            return Color{ 196, 164, 104, 255 };
        case IRON:            return Color{ 92, 98, 110, 255 };
        case BRASS:           return Color{ 196, 148, 64, 255 };
        case STONE_LIGHT:     return Color{ 176, 164, 146, 255 };
        case STONE_WORN:      return Color{ 116, 108, 100, 255 };
        case MORTAR:          return Color{ 196, 184, 164, 255 };
        case TILE_LIGHT:      return Color{ 204, 92, 62, 255 };
        case TILE_DARK:       return Color{ 128, 48, 42, 255 };
        case PLASTER_WORN:    return Color{ 214, 182, 138, 255 };
        case FABRIC_GREEN:    return Color{ 62, 128, 92, 255 };
        case FABRIC_PURPLE:   return Color{ 118, 72, 150, 255 };
        case LEATHER:         return Color{ 116, 72, 46, 255 };
        case EMBER:           return Color{ 255, 138, 48, 255 };
        case ASH:             return Color{ 168, 162, 154, 255 };
        case ORE:             return Color{ 104, 96, 92, 255 };
        case BARK:            return Color{ 92, 62, 40, 255 };
        case LEAF_FRUIT:      return Color{ 222, 84, 64, 255 };
        default: return WHITE;
    }
}

// Colore artistico del terreno tecnico trasformato in materiale "vero":
// rosso -> terra/ghiaia, verde -> erba/muschio, giallo -> roccia/scogliera,
// arancione -> fianchi rocciosi e terra esposta.
static Color terrainArtColor(int x, int y, int z, uint8_t id) {
    size_t idx = mapIdx(x, z);
    int topY = heightMap[idx];
    uint8_t topId = (topY > 0) ? gridData[gridIdx(x, topY, z)] : AIR;
    uint8_t biome = biomeMap[idx];
    float h1 = valueNoise(x * 0.085f, z * 0.085f, gWorldSeed + 8201u);
    float h2 = valueNoise(x * 0.030f, z * 0.030f, gWorldSeed + 8203u);
    float patch = valueNoise(x * 0.016f, z * 0.016f, gWorldSeed + 8211u);
    switch (id) {
        case PLAIN: {
            // Sentiero chiaro e consumato al centro, lastre di pietra a
            // chiazze grandi, bordi piu' scuri: si legge come percorso dungeon,
            // non come una striscia marrone piatta.
            float pd = pathDistance[idx];
            if (patch > 0.62f && h1 > 0.38f) return artisticPalette(PATH_STONE);
            if (pd < 7.0f && h2 > 0.42f) return Color{ 166, 128, 86, 255 };
            if (pd > 19.0f) return Color{ 126, 92, 58, 255 };
            return artisticPalette(PATH_DIRT);
        }
        case SLOPE: {
            // Verde a grandi chiazze per bioma: prato caldo, foresta profonda,
            // cristallo desaturato, portale con velo viola. Niente verde piatto.
            if (biome == BIOME_FOREST) {
                if (patch < 0.42f) return Color{ 34, 92, 48, 255 };
                if (h1 > 0.82f) return artisticPalette(MOSS);
                return Color{ 48, 112, 52, 255 };
            }
            if (biome == BIOME_CRYSTAL) {
                if (patch < 0.45f) return Color{ 58, 104, 70, 255 };
                if (h1 > 0.84f) return Color{ 92, 122, 84, 255 };
                return Color{ 66, 118, 66, 255 };
            }
            if (biome == BIOME_PORTAL) {
                if (patch < 0.45f) return Color{ 52, 100, 62, 255 };
                if (h1 > 0.86f) return Color{ 104, 104, 92, 255 };
                return Color{ 62, 118, 58, 255 };
            }
            if (patch < 0.36f) return artisticPalette(GRASS_DARK);
            if (patch > 0.72f) return Color{ 84, 146, 56, 255 };
            if (h1 > 0.86f) return artisticPalette(MOSS);
            return artisticPalette(GRASS);
        }
        case PEAK: {
            // Montagna calda stratificata, muschio solo in basso
            int band = ((y / 5) & 1);
            if (y < WORLD_Y_OFFSET + 14 && h1 > 0.72f) return artisticPalette(MOSS);
            if (band) return artisticPalette(CLIFF);
            return (h2 > 0.45f) ? artisticPalette(ROCK) : Color{ 116, 96, 84, 255 };
        }
        case WALL: {
            int depth = (topY > 0) ? (topY - y) : 99;
            int band = ((y / 4) & 1);
            if (topId == SLOPE) {
                if (depth <= 1) return artisticPalette(GRASS_DARK);
                if (depth <= 3) return Color{ 112, 78, 48, 255 }; // terra esposta
                // Cliff stratificata viola-marrone/grigia, come i bordi diorama
                if (band) return Color{ 104, 82, 76, 255 };
                return (h1 < 0.5f) ? artisticPalette(ROCK_DARK) : Color{ 122, 104, 92, 255 };
            }
            if (topId == PLAIN) {
                if (depth <= 3) return artisticPalette(PATH_DIRT);
                return band ? artisticPalette(ROCK) : artisticPalette(PATH_STONE);
            }
            if (topId == PEAK) return band ? artisticPalette(CLIFF) : artisticPalette(ROCK);
            return band ? Color{ 96, 78, 76, 255 } : artisticPalette(ROCK_DARK);
        }
        case VOID_PEAK: return Color{ 196, 158, 96, 255 };
        case VOID_ROCK: return Color{ 132, 92, 78, 255 };
        default: return artisticPalette(id);
    }
}

// Tipi di luce finta (Fase G) e di particella VFX
enum LightKind : uint8_t { LIGHT_LANTERN = 0, LIGHT_CRYSTAL_CYAN = 1, LIGHT_CRYSTAL_PURPLE = 2,
                           LIGHT_LAVA = 3, LIGHT_PORTAL = 4, LIGHT_WINDOW = 5, LIGHT_ALTAR = 6 };
enum ParticleKind : uint8_t { PART_FIREFLY = 0, PART_LEAF = 1, PART_DUST = 2, PART_SMOKE = 3,
                              PART_SPARK = 4, PART_PORTAL = 5, PART_EMBER = 6, PART_SPLASH = 7,
                              PART_BURST = 8, PART_TRAIL = 9, PART_HEAL = 10, PART_LOOT = 11, PART_RAIN = 12, PART_SNOW = 13, PART_RUNE = 14 };

// Sorgente di luce finta: colore, raggio in unita' mondo, intensita', flicker
struct LightSource {
    Vector3 pos; Color color; float radius; float intensity;
    uint8_t kind; float phase; float speed;
};

// Emettitore statico di particelle (camino, cristalli, portale, lava, acqua)
struct StaticEmitter { Vector3 pos; uint8_t kind; float radius; };

// Albero piazzato: usato per far cadere foglie vicino al player
struct TreeSpot { Vector2 pos; int topY; uint8_t kind; };

// Contatori e statistiche delle decorazioni (stampati nel report)
struct DecoStats {
    int trees = 0, oaks = 0, pines = 0, pinkTrees = 0;
    int bushes = 0, flowers = 0, grassTufts = 0, mushrooms = 0, vines = 0, crops = 0;
    int rocks = 0, boulders = 0, crystals = 0, stalagmites = 0;
    int lanterns = 0, signposts = 0, fences = 0, stalls = 0, crates = 0;
    int ruins = 0, portals = 0, altars = 0, huts = 0, mines = 0;
    int waterPools = 0, waterfalls = 0, landmarks = 0;
    int bridges = 0, vegClusters = 0, ruinClusters = 0;
    int smallProps18 = 0; // istanze prop piccoli contestuali a micro-voxel 1/8
    int voxels = 0; // voxel decorativi statici piazzati
};
static DecoStats decoStats;
static std::vector<LightSource> lightSources;   // tutte le luci emissive della mappa
static std::vector<StaticEmitter> staticEmitters; // emettitori di particelle
static std::vector<TreeSpot> treeSpots;         // alberi (foglie che cadono)
static Vector2 gPortalSite = { 0.0f, 0.0f };    // centro del landmark portale
static bool gPortalSiteOk = false;              // true se il portale ha un sito
static Vector2 gSpawnNode = { 0.0f, 0.0f };     // spawn della mappa corrente
// Cluster v3: centri vegetazione alta fitta e rovine (scatter denso locale)
struct ClusterSpot { float x, z, r; };
static std::vector<ClusterSpot> gVegClusters;
static std::vector<ClusterSpot> gRuinClusters;
static std::vector<Vector2> gBridgeSpots;
static std::vector<Vector2> gLakeSpots;
// Centri prop complesse per viste close-up autotest (demo prima/dopo)
static Vector2 gHutSpot{0,0}, gStallSpot{0,0}, gWellSpot{0,0}, gTentSpot{0,0};
static Vector2 gOvenSpot{0,0}, gStatueSpot{0,0}, gArchSpot{0,0}, gAltarSpot{0,0};
static Vector2 gMineSpot{0,0};
static bool gHutSpotOk=false, gStallSpotOk=false, gWellSpotOk=false, gTentSpotOk=false;
static bool gOvenSpotOk=false, gStatueSpotOk=false, gArchSpotOk=false, gAltarSpotOk=false;
static bool gMineSpotOk=false;
static Vector2 gGardenSpot{0,0}, gDetailVillageSpot{0,0};
static bool gGardenSpotOk=false, gDetailVillageSpotOk=false;

// Ancore contestuali per prop piccoli 1/8: registrate quando un landmark
// viene piazzato, usate dopo scatter per dettagli coerenti col luogo.
enum DetailAnchorKind : uint8_t {
    ANCHOR_HUT=0, ANCHOR_STALL=1, ANCHOR_GARDEN=2, ANCHOR_WELL=3,
    ANCHOR_TENT=4, ANCHOR_OVEN=5, ANCHOR_SMALLPROPS=6, ANCHOR_GATE=7,
    ANCHOR_STATUE=8, ANCHOR_ARCH=9, ANCHOR_PORTAL=10, ANCHOR_ALTAR=11,
    ANCHOR_RUINS=12, ANCHOR_MINE=13, ANCHOR_LAKE=14
};
struct DetailAnchor { uint8_t kind; float x, z; int baseY; };
static std::vector<DetailAnchor> gDetailAnchors;
// Ingressi dungeon istanziati: la superficie resta intatta, l'interno vive
// in un environment separato generato deterministicamente dal seed mondo.
struct DungeonEntrance { float x, z; int baseY; int kind; };
// kind: 0 rovine sotterranee, 1 isola forestale, 2 montano, 3 castello celeste
static const char* dungeonKindName(int kind) {
    switch (kind) {
        case 1: return "Isola forestale";
        case 2: return "Dungeon montano";
        case 3: return "Castello nel void";
        case 4: return "Dungeon del Tempo";
        default: return "Dungeon sotterraneo";
    }
}
static std::vector<DungeonEntrance> gDungeonEntrances;
static void addDetailAnchor(uint8_t kind, float x, float z, int baseY) {
    gDetailAnchors.push_back(DetailAnchor{kind, x, z, baseY});
}

// Registra una luce finta nella lista
static void addLight(Vector3 pos, Color color, float radius, float intensity, uint8_t kind, float phase, float speed) {
    LightSource l; l.pos = pos; l.color = color; l.radius = radius; l.intensity = intensity;
    l.kind = kind; l.phase = phase; l.speed = speed;
    lightSources.push_back(l);
}

// Blocco in cima alla colonna di terreno (AIR se void o fuori mappa)
static inline uint8_t terrainTopBlock(int x, int z) {
    if (x < 0 || x >= WORLD_X || z < 0 || z >= WORLD_Z) return AIR;
    int h = heightMap[mapIdx(x, z)];
    if (h <= 0) return AIR;
    return gridData[gridIdx(x, h, z)];
}

// Scrive un voxel decorativo solo se la cella e' libera e il budget non e' finito
static bool decoSet(int x, int y, int z, uint8_t id) {
    if (!inWorld(x, y, z)) return false;
    if (y <= 0 || y >= WORLD_Y - 1) return false;
    size_t idx = gridIdx(x, y, z);
    if (gridData[idx] != AIR) return false;
    if (decoStats.voxels >= MAX_STATIC_DECORATION_VOXELS) return false;
    gridData[idx] = id;
    decoStats.voxels++;
    return true;
}

// Ridipinge un voxel decorativo gia' piazzato (dettagli di superficie:
// giunti, venature, usura) senza mai toccare il terreno di generazione.
static bool decoPaint(int x, int y, int z, uint8_t id) {
    if (!inWorld(x, y, z) || y <= 0 || y >= WORLD_Y - 1) return false;
    if (y <= heightMap[mapIdx(x, z)]) return false; // terreno: intatto
    size_t idx = gridIdx(x, y, z);
    if (gridData[idx] == AIR || gridData[idx] == WATER || gridData[idx] == WATER_DEEP) return false;
    gridData[idx] = id;
    return true;
}
// Parallelepipedo voxel pieno (travi, pannelli, basamenti)
static void decoBox(int x0, int y0, int z0, int x1, int y1, int z1, uint8_t id) {
    for (int y = std::min(y0,y1); y <= std::max(y0,y1); y++)
        for (int z = std::min(z0,z1); z <= std::max(z0,z1); z++)
            for (int x = std::min(x0,x1); x <= std::max(x0,x1); x++) decoSet(x, y, z, id);
}
// Linea voxel a gradini: controventi, corde, catene, manovelle, rami
static void decoLine(int x0, int y0, int z0, int x1, int y1, int z1, uint8_t id) {
    int steps = std::max({abs(x1-x0), abs(y1-y0), abs(z1-z0), 1});
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / (float)steps;
        decoSet((int)roundf(x0 + (x1-x0)*t), (int)roundf(y0 + (y1-y0)*t),
                (int)roundf(z0 + (z1-z0)*t), id);
    }
}
// Corda/catena con freccia (sag) tra due punti: parapetti e lanterne appese
static void decoSagLine(int x0, int y0, int z0, int x1, int y1, int z1, float sag, uint8_t id) {
    int steps = std::max({abs(x1-x0), abs(y1-y0), abs(z1-z0), 1});
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / (float)steps;
        float drop = sag * 4.0f * t * (1.0f - t);
        decoSet((int)roundf(x0 + (x1-x0)*t), (int)roundf(y0 + (y1-y0)*t - drop),
                (int)roundf(z0 + (z1-z0)*t), id);
    }
}

// Segna una cella come occupata da una decorazione (blocks = blocca il passaggio)
static inline void occMark(int x, int z, bool blocks) {
    if (x < 0 || x >= WORLD_X || z < 0 || z >= WORLD_Z) return;
    decoOccupancy[mapIdx(x, z)] = 1;
    if (blocks) decoBlocked[mapIdx(x, z)] = 1;
}

// Segna un cerchio di celle come occupate
static void circleOcc(int cx, int cz, int r, bool blocks) {
    for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++)
        if (dx * dx + dz * dz <= r * r) occMark(cx + dx, cz + dz, blocks);
}

// Controlla un sito verde per una struttura: terra piena, piatta entro maxSlope,
// libera da rosso, percorso, giallo e decorazioni gia' piazzate.
static bool greenSiteCheck(int x, int z, int radius, int maxSlope, int& outMinTop, int& outMaxTop) {
    if (x - radius < 2 || x + radius >= WORLD_X - 2 || z - radius < 2 || z + radius >= WORLD_Z - 2) return false;
    int minH = 1000000, maxH = -1;
    for (int dz = -radius; dz <= radius; dz++) {
        for (int dx = -radius; dx <= radius; dx++) {
            if (dx * dx + dz * dz > radius * radius) continue;
            int cx = x + dx, cz = z + dz;
            size_t idx = mapIdx(cx, cz);
            if (shapeMask[idx] < 0.86f) return false;
            if (pathMask[idx] > 0.02f) return false;
            if (pathDistance[idx] < (float)(radius + 22)) return false;
            if (decoOccupancy[idx] != 0) return false;
            if (terrainTopBlock(cx, cz) != SLOPE) return false;
            int h = heightMap[idx];
            if (h <= 0) return false;
            if (h >= WORLD_Y_OFFSET + YELLOW_START_VOXELS - 4) return false; // troppo vicino al giallo
            minH = std::min(minH, h); maxH = std::max(maxH, h);
        }
    }
    if (maxH - minH > maxSlope) return false;
    outMinTop = minH; outMaxTop = maxH;
    return true;
}

// ----------------------------------------------------------------------------
// FASE D: vegetazione voxel
// ----------------------------------------------------------------------------

// Rampicante: blocchi VINE in colonna verso il basso, si ferma al primo ostacolo
static void placeVineStrand(int x, int startY, int z, int length) {
    for (int i = 0; i < length; i++) {
        if (!decoSet(x, startY - i, z, VINE)) break;
    }
    decoStats.vines++;
}

// Blocco foglia per la chioma: piu' scuro sotto, piu' chiaro sopra
static uint8_t leafBlockAt(bool pink, float t, float rnd) {
    if (pink) {
        if (t < 0.30f) return LEAVES_PINK_DARK;
        if (t > 0.65f && rnd < 0.55f) return LEAVES_PINK_LIGHT;
        return LEAVES_PINK;
    }
    if (t < 0.30f || rnd < 0.14f) return LEAVES_DARK;
    if (t > 0.55f && rnd < 0.55f) return LEAVES_LIGHT;
    return LEAVES;
}

// Blob sferico-irregolare di foglie: centro (cx, cy, cz), raggio r
static void placeLeafBlob(int cx, int cy, int cz, float r, uint32_t seed, bool pink, int baseY, int topY) {
    int ri = (int)ceilf(r);
    for (int dy = -ri; dy <= ri; dy++) {
        for (int dz = -ri; dz <= ri; dz++) {
            for (int dx = -ri; dx <= ri; dx++) {
                float d = sqrtf((float)dx * dx + (float)dy * dy * 1.35f + (float)dz * dz);
                float wobble = (hash3D(cx + dx, cy + dy, cz + dz, seed) - 0.5f) * 1.6f;
                if (d + wobble > r) continue;
                int x = cx + dx, y = cy + dy, z = cz + dz;
                if (!inWorld(x, y, z) || gridData[gridIdx(x, y, z)] != AIR) continue;
                float t = (topY > baseY) ? (float)(y - baseY) / (float)(topY - baseY) : 0.5f;
                decoSet(x, y, z, leafBlockAt(pink, t, hash3D(x, y, z, seed + 7u)));
            }
        }
    }
}

// Quercia voxel: tronco irregolare, rami e chioma a piu' blob.
// pink = albero rosa; big = albero grande landmark.
static void placeOakTree(int x, int z, int topY, int height, bool pink, bool big, uint32_t seed) {
    Rng rng = { seed ^ ((uint32_t)x * 73856093u) ^ ((uint32_t)z * 19349663u) ^ 0x0a11ce5u };
    float ox = 0.0f, oz = 0.0f;
    float driftX = rng.range(-0.05f, 0.05f), driftZ = rng.range(-0.05f, 0.05f);
    int canopyBase = topY + height - (int)(height * 0.35f);
    // Tronco: 1x1 (o 2x2 per gli alberi grandi) con leggera deriva
    for (int i = 0; i < height; i++) {
        int tx = x + (int)floorf(ox + 0.5f), tz = z + (int)floorf(oz + 0.5f), ty = topY + 1 + i;
        uint8_t wb = (i < 2) ? BARK : ((i % 5 == 0) ? WOOD_DARK : ((i % 3 == 0) ? WOOD_WEATHERED : WOOD));
        decoSet(tx, ty, tz, wb);
        if (i < height - 3) { decoSet(tx + 1, ty, tz, wb); decoSet(tx, ty, tz + 1, wb); decoSet(tx + 1, ty, tz + 1, wb); } // tronco tozzo 2x2
        ox += driftX; oz += driftZ;
    }
    int ttx = x + (int)floorf(ox + 0.5f), ttz = z + (int)floorf(oz + 0.5f), tty = topY + height;
    int canopyTopY = tty + 4;
    // Rami: 3-4 rami corti che partono dalla parte alta del tronco
    int branchCount = 3 + (int)(rng.f() * 2.0f);
    for (int b = 0; b < branchCount; b++) {
        float ang = (float)b * (6.2831853f / (float)branchCount) + rng.range(-0.4f, 0.4f);
        int by = tty - 1 - (int)(rng.f() * (float)(height / 4));
        int blen = 3 + (int)(rng.f() * 3.0f), bx = ttx, bz = ttz;
        for (int s = 0; s < blen; s++) {
            bx = ttx + (int)roundf(cosf(ang) * (float)s);
            bz = ttz + (int)roundf(sinf(ang) * (float)s);
            decoSet(bx, by + s / 2, bz, WOOD);
        }
        float br = rng.range(3.2f, 4.4f) * (big ? 1.3f : 1.0f);
        placeLeafBlob(bx, by + blen / 2 + 2, bz, br, seed + (uint32_t)b * 17u, pink, canopyBase, canopyTopY);
    }
    // Chioma principale: blob centrale + blob secondario in cima
    float mainR = rng.range(5.0f, 6.4f) * (big ? 1.35f : 1.0f);
    placeLeafBlob(ttx, tty + 1, ttz, mainR, seed + 101u, pink, canopyBase, canopyTopY);
    placeLeafBlob(ttx + (int)rng.range(-2.0f, 2.99f), tty + 3, ttz + (int)rng.range(-2.0f, 2.99f), mainR * 0.72f, seed + 103u, pink, canopyBase, canopyTopY);
    decoSet(ttx, tty + 1, ttz, WOOD_DARK);
    // Radici affioranti e corteccia a strisce sul tronco tozzo
    for (int k = 0; k < 4; k++) {
        float a = (float)k * 1.571f + rng.range(-0.3f, 0.3f);
        decoLine(x, topY + 2, z, x + (int)roundf(cosf(a) * 3.0f), topY + 1,
                 z + (int)roundf(sinf(a) * 3.0f), BARK);
    }
    for (int i = 2; i < height - 2; i += 2) decoPaint(x, topY + 1 + i, z, BARK);
    if (big) {
        // Frutti/lanterne appese alla chioma dell'albero landmark
        for (int k = 0; k < 5; k++) {
            float a = (float)k * 1.257f;
            int fx = ttx + (int)roundf(cosf(a) * mainR * 0.75f);
            int fz = ttz + (int)roundf(sinf(a) * mainR * 0.75f);
            decoSet(fx, tty - 1, fz, (k == 0) ? LANTERN : LEAF_FRUIT);
            if (k == 0) addLight(Vector3{(fx + .5f) * CUBE_SIZE, (float)(tty - 1) * CUBE_SIZE, (fz + .5f) * CUBE_SIZE},
                                 Color{255,196,108,255}, 2.6f, .8f, LIGHT_LANTERN, 1.7f, 2.f);
        }
        placeVineStrand(ttx + 3, tty, ttz - 2, 5);
    }
    // Occupazione: solo il tronco blocca (la chioma puo' sporgere)
    occMark(x, z, true);
    if (big) circleOcc(x, z, 1, true);
    treeSpots.push_back(TreeSpot{ Vector2{ (float)x, (float)z }, topY, (uint8_t)(pink ? 2 : 0) });
    decoStats.trees++; if (pink) decoStats.pinkTrees++; else decoStats.oaks++;
}

// Pino voxel: tronco visibile e livelli conici di foglie sempre piu' stretti
static void placePineTree(int x, int z, int topY, int height, uint32_t seed) {
    for (int i = 0; i < height; i++) { uint8_t wb=(i % 6 == 5) ? WOOD_DARK : WOOD; decoSet(x, topY + 1 + i, z, wb); if (i < height - 4) { decoSet(x+1, topY+1+i, z, wb); decoSet(x, topY+1+i, z+1, wb); } }
    int top = topY + height;
    int layers = std::max(6, height / 2);
    for (int l = 0; l < layers; l++) {
        int ly = top - layers + l + 2;
        float tt = (float)l / (float)(layers - 1);
        float r = (1.0f - tt) * 5.6f + 1.2f;
        int ri = (int)ceilf(r);
        for (int dz = -ri; dz <= ri; dz++) for (int dx = -ri; dx <= ri; dx++) {
            float wob = (hash3D(x + dx, ly, z + dz, seed + 31u) - 0.5f) * 0.9f;
            if ((float)(dx * dx + dz * dz) + wob > r * r) continue;
            uint8_t lb = (tt < 0.30f) ? LEAVES_DARK : ((tt > 0.70f && ((dx + dz) & 1) == 0) ? LEAVES_LIGHT : LEAVES);
            decoSet(x + dx, ly, z + dz, lb);
        }
    }
    decoSet(x, top + 2, z, LEAVES_LIGHT);
    // Bordi livelli cadenti, pigne e radici: silhouette pino piu' credibile
    for (int l = 0; l < layers; l += 2) {
        int ly = top - layers + l + 2;
        float tt = (float)l / (float)(layers - 1);
        float r = (1.0f - tt) * 5.6f + 1.2f;
        for (int k = 0; k < 6; k++) {
            float a = (float)k * 1.047f + (float)l * 0.4f;
            int ex = x + (int)roundf(cosf(a) * r), ez = z + (int)roundf(sinf(a) * r);
            decoSet(ex, ly - 1, ez, LEAVES_DARK);
            if ((k + l) % 3 == 0) decoSet(ex, ly - 2, ez, LEATHER); // pigna
        }
    }
    for (int k = 0; k < 4; k++) {
        float a = (float)k * 1.571f + 0.4f;
        decoLine(x, topY + 2, z, x + (int)roundf(cosf(a) * 3.0f), topY + 1,
                 z + (int)roundf(sinf(a) * 3.0f), BARK);
    }
    occMark(x, z, true);
    treeSpots.push_back(TreeSpot{ Vector2{ (float)x, (float)z }, topY, 1 });
    decoStats.trees++; decoStats.pines++;
}

// Cespuglio voxel irregolare, con eventuali fiorellini/bacche in cima
static void placeBush(int x, int z, int topY, uint32_t seed, bool withFlowers) {
    Rng rng = { seed ^ 0x51b0b5u };
    int radius = 3 + (int)(rng.f() * 2.0f);  // 3..4 chunky
    int height = 4 + (int)(rng.f() * 3.0f);  // 4..6
    for (int dy = 0; dy < height; dy++) {
        float r = (float)radius * (1.0f - 0.18f * (float)dy);
        int ri = (int)ceilf(r);
        for (int dz = -ri; dz <= ri; dz++) for (int dx = -ri; dx <= ri; dx++) {
            float d = sqrtf((float)(dx * dx + dz * dz));
            if (d > r + (hash3D(x + dx, topY + dy, z + dz, seed) - 0.5f) * 0.9f) continue;
            uint8_t lb = (dy == 0) ? LEAVES_DARK : ((dy == height - 1 && ((dx + dz) & 1)) ? LEAVES_LIGHT : LEAVES);
            bool placed = decoSet(x + dx, topY + 1 + dy, z + dz, lb);
            if (placed && withFlowers && dy == height - 1 && hash3D(x + dx, topY + dy, z + dz, seed + 9u) < 0.22f) {
                uint8_t fb = (hash3D(x + dx, dy, z + dz, seed + 13u) < 0.5f) ? FLOWER_RED : FLOWER_YELLOW;
                decoSet(x + dx, topY + 2 + dy, z + dz, fb);
            }
        }
    }
    circleOcc(x, z, 1, true);
    decoStats.bushes++;
}

// Ciuffo d'erba alta: 1-3 colonnine di GRASS_TUFT di altezza diversa (1-4 voxel)
static void placeGrassTuft(int x, int z, uint32_t seed, bool tall) {
    Rng rng = { seed ^ ((uint32_t)x * 2654435761u) ^ ((uint32_t)z * 40503u) };
    static const int ox[4] = { 0, 1, -1, 0 };
    static const int oz[4] = { 0, 0, 1, -1 };
    int blades = tall ? (2 + (int)(rng.f() * 2.0f)) : (1 + (int)(rng.f() * 2.0f));
    int baseH = tall ? 3 : 2;
    for (int b = 0; b < blades; b++) {
        int bx = x + ox[b], bz = z + oz[b];
        if (bx < 0 || bx >= WORLD_X || bz < 0 || bz >= WORLD_Z) continue;
        if (terrainTopBlock(bx, bz) != SLOPE) continue;
        int ty = heightMap[mapIdx(bx, bz)];
        int bh = std::max(1, baseH - b + (int)(rng.f() * 2.0f));
        for (int i = 0; i < bh; i++) decoSet(bx, ty + 1 + i, bz, GRASS_TUFT);
    }
    decoStats.grassTufts++;
}

// Fiore voxel: stelo GRASS_DARK (1-2 voxel) e testa colorata
static void placeFlower(int x, int z, uint32_t seed) {
    int ty = heightMap[mapIdx(x, z)];
    float h = hash3D(x, ty, z, seed + 3u);
    uint8_t head = (h < 0.40f) ? FLOWER_RED : ((h < 0.75f) ? FLOWER_YELLOW : FLOWER_WHITE);
    int stemH = 1 + (int)(hash3D(x, ty, z, seed + 5u) * 2.0f);
    for (int i = 0; i < stemH; i++) decoSet(x, ty + 1 + i, z, GRASS_DARK);
    decoSet(x, ty + 1 + stemH, z, head);
    decoStats.flowers++;
}

// Orto: terreno agricolo FARM_SOIL con file di coltivazioni CROP.
// Restituisce false (senza piazzare nulla) se l'area non e' verde libera.
static bool placeCropPatch(int x0, int z0, int w, int d, uint32_t seed) {
    for (int dz = 0; dz < d; dz++) for (int dx = 0; dx < w; dx++) {
        int tx = x0 + dx, tz = z0 + dz;
        if (tx < 1 || tx >= WORLD_X - 1 || tz < 1 || tz >= WORLD_Z - 1) return false;
        size_t idx = mapIdx(tx, tz);
        if (shapeMask[idx] < 0.86f || decoOccupancy[idx] != 0) return false;
        if (terrainTopBlock(tx, tz) != SLOPE) return false;
        if (pathMask[idx] > 0.01f || pathDistance[idx] < 20.0f) return false;
    }
    for (int dz = 0; dz < d; dz++) for (int dx = 0; dx < w; dx++) {
        int tx = x0 + dx, tz = z0 + dz;
        int ty = heightMap[mapIdx(tx, tz)];
        decoSet(tx, ty + 1, tz, FARM_SOIL);
        if ((dz % 2 == 0) && (dx % 2 == 0) && hash3D(tx, ty, tz, seed + 3u) < 0.82f) {
            decoSet(tx, ty + 2, tz, GRASS_DARK);
            if (hash3D(tx, ty, tz, seed + 7u) < 0.7f) decoSet(tx, ty + 3, tz, CROP);
        }
        occMark(tx, tz, false);
        decoStats.crops++;
    }
    gGardenSpot = Vector2{(float)x0 + w * 0.5f, (float)z0 + d * 0.5f}; gGardenSpotOk = true;
    addDetailAnchor(ANCHOR_GARDEN, gGardenSpot.x, gGardenSpot.y, heightMap[mapIdx(x0 + w/2, z0 + d/2)]);
    return true;
}

// ----------------------------------------------------------------------------
// FASE E: rocce, cristalli e piccoli dettagli naturali
// ----------------------------------------------------------------------------

// Masso voxel irregolare: cupola schiacciata con muschio in cima
static void placeBoulder(int x, int z, int topY, uint32_t seed, float scale) {
    Rng rng = { seed ^ 0xb01d3u };
    float r = rng.range(2.6f, 4.2f) * scale;
    float hgt = rng.range(2.6f, 5.0f) * scale;
    int ri = (int)ceilf(r * 1.2f);
    int hi = (int)hgt + 1;
    for (int dy = 0; dy <= hi; dy++) {
        float tt = (float)dy / std::max(1.0f, hgt);
        float ring = r * sqrtf(std::max(0.0f, 1.0f - tt * tt * 0.85f));
        for (int dz = -ri; dz <= ri; dz++) for (int dx = -ri; dx <= ri; dx++) {
            float wob = (hash3D(x + dx, topY + dy, z + dz, seed) - 0.5f) * 1.4f;
            if ((float)(dx * dx + dz * dz) > (ring + wob) * (ring + wob)) continue;
            uint8_t rb = (dy == 0) ? ROCK_DARK : ((hash3D(x + dx, topY + dy, z + dz, seed + 5u) < 0.30f) ? ROCK_DARK : ROCK);
            if (dy == hi && hash3D(x + dx, dy, z + dz, seed + 7u) < 0.20f) rb = MOSS;
            decoSet(x + dx, topY + 1 + dy, z + dz, rb);
        }
    }
    circleOcc(x, z, (int)ceilf(r), true);
    decoStats.rocks++; decoStats.boulders++;
}

// Gruppo di 2-4 rocce piccole (1-2 voxel di altezza) attorno a un punto
static void placeRockCluster(int x, int z, uint32_t seed) {
    Rng rng = { seed ^ 0x40cc1u };
    int n = 2 + (int)(rng.f() * 3.0f);
    for (int i = 0; i < n; i++) {
        int ex = x + (int)rng.range(-3.0f, 3.99f), ez = z + (int)rng.range(-3.0f, 3.99f);
        if (terrainTopBlock(ex, ez) != SLOPE) continue;
        int ty = heightMap[mapIdx(ex, ez)];
        int hh = 1 + (int)(rng.f() * 2.0f);
        for (int dy = 0; dy < hh; dy++) {
            int span = (dy == 0) ? 1 : 0;
            for (int ddz = 0; ddz <= span; ddz++) for (int ddx = 0; ddx <= span; ddx++)
                decoSet(ex + ddx, ty + 1 + dy, ez + ddz, (hash3D(ex + ddx, dy, ez + ddz, seed) < 0.4f) ? ROCK_DARK : ROCK);
        }
        occMark(ex, ez, true);
    }
    decoStats.rocks++;
}

// Grappolo di cristalli a gradini: base 2x2, corpo 1x1 con punta spostata.
// withLight = aggiunge luce finta e emettitore di scintille.
static void placeCrystalCluster(int x, int z, uint32_t seed, bool purple, float scale, bool withLight) {
    Rng rng = { seed ^ 0xc7f5u };
    int count = 3 + (int)(rng.f() * 3.0f);
    uint8_t mat = purple ? CRYSTAL_PURPLE : CRYSTAL_CYAN;
    int bestH = 0, bestX = x, bestZ = z, bestTop = 0;
    for (int i = 0; i < count; i++) {
        int px = x + ((i == 0) ? 0 : (int)rng.range(-3.0f, 3.99f));
        int pz = z + ((i == 0) ? 0 : (int)rng.range(-3.0f, 3.99f));
        uint8_t top = terrainTopBlock(px, pz);
        if (top != SLOPE && top != PEAK) continue;
        int ty = heightMap[mapIdx(px, pz)];
        int h = (i == 0) ? (int)(rng.range(6.0f, 10.0f) * scale) : (int)(rng.range(2.0f, 5.0f) * scale);
        h = std::max(2, std::min(h, 22));
        int baseH = std::max(1, h / 3);
        // Base 2x2 solo su colonne con terreno solido: se una colonna vicina
        // e' piu' bassa, il cristallo scende fino ad appoggiarsi; se sotto
        // c'e' void o un salto eccessivo, quella colonna viene scartata.
        for (int dz = 0; dz <= 1; dz++) for (int dx = 0; dx <= 1; dx++) {
            int bx = px + dx, bz = pz + dz;
            uint8_t btop = terrainTopBlock(bx, bz);
            if (btop != SLOPE && btop != PEAK) continue;
            int bty = heightMap[mapIdx(bx, bz)];
            if (ty - bty > 8) continue;
            int startY = std::min(ty, bty) + 1;
            for (int y = startY; y <= ty + baseH; y++) decoSet(bx, y, bz, mat);
        }
        // punta piu' stretta (1x1) con spostamento a gradino
        int tipX = px + ((rng.f() < 0.5f) ? 1 : 0);
        int tipZ = pz + ((rng.f() < 0.5f) ? 1 : 0);
        for (int dy = baseH; dy < h; dy++) decoSet(tipX, ty + 1 + dy, tipZ, mat);
        occMark(px, pz, true);
        if (h > bestH) { bestH = h; bestX = px; bestZ = pz; bestTop = ty; }
    }
    if (withLight && bestH > 0) {
        Vector3 lp = { (bestX + 0.5f) * CUBE_SIZE, (float)(bestTop + bestH) * CUBE_SIZE, (bestZ + 0.5f) * CUBE_SIZE };
        addLight(lp, purple ? Color{ 150, 90, 255, 255 } : Color{ 80, 230, 235, 255 }, 5.4f, 1.0f,
                 purple ? LIGHT_CRYSTAL_PURPLE : LIGHT_CRYSTAL_CYAN, rng.range(0.0f, 6.28f), 1.2f);
        staticEmitters.push_back(StaticEmitter{ lp, PART_SPARK, 1.0f });
    }
    decoStats.crystals++;
}

// Verifica che un'impronta 3x3 abbia un appoggio solido entro 6 voxel.
// Le colonne piu' basse ricevono un pilastro di sostegno; sopra void o
// salti maggiori la decorazione non viene piazzata affatto.
static bool supportFootprint3x3(int x, int topY, int z) {
    for (int dz = 0; dz < 3; dz++) for (int dx = 0; dx < 3; dx++) {
        int bx = x + dx, bz = z + dz;
        if (!inWorld(bx, topY, bz)) return false;
        if (gridData[gridIdx(bx, topY, bz)] != AIR) continue;
        int supportY = -1;
        for (int y = topY - 1; y >= std::max(1, topY - 6); y--) {
            if (gridData[gridIdx(bx, y, bz)] != AIR) { supportY = y; break; }
        }
        if (supportY < 0) return false;
    }
    for (int dz = 0; dz < 3; dz++) for (int dx = 0; dx < 3; dx++) {
        int bx = x + dx, bz = z + dz;
        for (int y = topY; y >= std::max(1, topY - 6); y--) {
            if (gridData[gridIdx(bx, y, bz)] != AIR) break;
            decoSet(bx, y, bz, WOOD_DARK);
        }
    }
    return true;
}

// Cassa in legno 3x3x3 con bordi piu' scuri, appoggiata a topY
static void placeCrate(int x, int topY, int z) {
    if (!supportFootprint3x3(x, topY, z)) return;
    for (int dy = 0; dy < 3; dy++) for (int dz = 0; dz < 3; dz++) for (int dx = 0; dx < 3; dx++) {
        bool edge = (dx == 0 || dx == 2 || dz == 0 || dz == 2 || dy == 0 || dy == 2);
        uint8_t m = edge ? WOOD_DARK : ((dy == 1) ? WOOD_LIGHT : WOOD);
        if (dy == 2 && dx == 1 && dz == 1) m = WOOD_WEATHERED; // coperchio consumato
        decoSet(x + dx, topY + 1 + dy, z + dz, m);
    }
    // diagonale frontale, angolari metallici e chiodi (brass)
    decoPaint(x, topY + 1, z, WOOD_WEATHERED); decoPaint(x + 1, topY + 2, z, WOOD_WEATHERED);
    decoPaint(x + 2, topY + 3, z, WOOD_WEATHERED);
    decoPaint(x, topY + 3, z, IRON); decoPaint(x + 2, topY + 3, z, IRON);
    decoPaint(x, topY + 1, z + 2, IRON); decoPaint(x + 2, topY + 1, z + 2, IRON);
    decoPaint(x + 1, topY + 3, z, BRASS);
    circleOcc(x + 1, z + 1, 2, true);
    decoStats.crates++;
}

// Barile voxel a gradini (3x3, angoli smussati, fasce in metallo)
static void placeBarrel(int x, int topY, int z) {
    if (!supportFootprint3x3(x, topY, z)) return;
    for (int dy = 0; dy <= 4; dy++) for (int dz = 0; dz <= 2; dz++) for (int dx = 0; dx <= 2; dx++) {
        if ((dy == 0 || dy == 4) && (dx == 0 || dx == 2) && (dz == 0 || dz == 2)) continue;
        // doghe verticali alternate, fasce ferro con rivetti, coperchio a assi
        uint8_t b = (dy == 1 || dy == 3) ? IRON : (((dx + dz) & 1) ? WOOD : WOOD_LIGHT);
        if (dy == 0) b = WOOD_WEATHERED;
        if (dy == 4) b = (dx == 1) ? WOOD_DARK : WOOD_LIGHT;
        decoSet(x + dx, topY + 1 + dy, z + dz, b);
    }
    decoPaint(x + 1, topY + 2, z, BRASS); decoPaint(x + 1, topY + 4, z, BRASS);
    decoPaint(x, topY + 2, z + 1, BRASS); decoPaint(x + 2, topY + 4, z + 1, BRASS);
    circleOcc(x + 1, z + 1, 2, true);
}

// ----------------------------------------------------------------------------
// FASE F: strutture e landmark voxel
// ----------------------------------------------------------------------------

// Cartello di legno vicino allo spawn, orientato verso il punto di partenza
static void placeSignpostNear(Vector2 start, uint32_t seed) {
    Rng rng = { seed ^ 0x51990u };
    for (int attempt = 0; attempt < 300; attempt++) {
        float a = rng.range(0.0f, 6.2831853f);
        float d = rng.range(26.0f, 46.0f);
        int sx = (int)(start.x + cosf(a) * d), sz = (int)(start.y + sinf(a) * d);
        if (sx < 3 || sx >= WORLD_X - 3 || sz < 3 || sz >= WORLD_Z - 3) continue;
        size_t idx = mapIdx(sx, sz);
        if (shapeMask[idx] < 0.86f || decoOccupancy[idx] != 0 || pathMask[idx] > 0.01f) continue;
        if (pathDistance[idx] < 23.0f || pathDistance[idx] > 40.0f) continue;
        if (terrainTopBlock(sx, sz) != SLOPE) continue;
        int ty = heightMap[idx];
        // palo e due tavole voxel poste verso lo spawn
        for (int y = 1; y <= 7; y++) decoSet(sx, ty + y, sz, WOOD_DARK);
        int dirX = (start.x > (float)sx) ? 1 : -1;
        for (int s = 0; s < 3; s++) decoSet(sx + dirX * s, ty + 6, sz, WOOD);
        for (int s = 0; s < 2; s++) decoSet(sx + dirX * s, ty + 5, sz, WOOD);
        occMark(sx, sz, true);
        decoStats.signposts++;
        return;
    }
}

// Recinto voxel: pali ogni 3 celle e traversine di legno tra un palo e l'altro
static void placeFenceLine(int x0, int z0, int x1, int z1, uint32_t seed) {
    int dx = (x1 > x0) ? 1 : ((x1 < x0) ? -1 : 0);
    int dz = (z1 > z0) ? 1 : ((z1 < z0) ? -1 : 0);
    int x = x0, z = z0, step = 0;
    while (step <= 400) {
        if (terrainTopBlock(x, z) == SLOPE) {
            int ty = heightMap[mapIdx(x, z)];
            if (step % 3 == 0) {
                decoSet(x, ty + 1, z, WOOD_DARK); decoSet(x, ty + 2, z, WOOD_DARK); decoSet(x, ty + 3, z, WOOD_DARK);
            } else {
                decoSet(x, ty + 2, z, WOOD);
            }
            occMark(x, z, true);
        }
        if (x == x1 && z == z1) break;
        x += dx; z += dz; step++;
    }
    decoStats.fences++;
}

// Bancarella del villaggio: banco, pali, tettoia a strisce rosse/bianche,
// merci colorate, casse, barili e lanterne calde
static void placeMarketStall(int x0, int z0, int baseY, uint32_t seed) {
    // fondazione: riempie sotto baseY fino al terreno
    for (int dz = 0; dz < 6; dz++) for (int dx = 0; dx < 9; dx++) {
        int tx = x0 + dx, tz = z0 + dz;
        int ty = heightMap[mapIdx(tx, tz)];
        for (int y = ty + 1; y < baseY; y++) decoSet(tx, y, tz, ROCK);
    }
    // banco in legno (lato davanti)
    for (int dx = 0; dx < 9; dx++) for (int dz = 0; dz < 2; dz++)
        for (int y = 1; y <= 3; y++) decoSet(x0 + dx, baseY + y, z0 + dz, (y == 3) ? WOOD : WOOD_DARK);
    // merci colorate sul banco
    for (int dx = 1; dx < 8; dx += 2) {
        uint8_t item = (dx % 4 == 1) ? PRODUCE_RED : PRODUCE_YELLOW;
        decoSet(x0 + dx, baseY + 4, z0, item);
        if (hash3D(x0 + dx, baseY, z0, seed) < 0.5f) decoSet(x0 + dx, baseY + 4, z0 + 1, FLOWER_WHITE);
    }
    // pali angolari
    static const int postX[2] = { 0, 8 };
    static const int postZ[2] = { 0, 5 };
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++)
        for (int y = 1; y <= 9; y++) decoSet(x0 + postX[a], baseY + y, z0 + postZ[b], (y <= 3 || y >= 8) ? WOOD_DARK : WOOD);
    // tettoia a strisce (bordo y+9, copertura y+10)
    for (int dz = -1; dz <= 6; dz++) for (int dx = -1; dx <= 9; dx++) {
        uint8_t fab = ((((dx + dz) >> 1) & 1) != 0) ? FABRIC_RED : FABRIC_WHITE;
        decoSet(x0 + dx, baseY + 10, z0 + dz, fab);
        if (dz == -1 || dz == 6 || dx == -1 || dx == 9) decoSet(x0 + dx, baseY + 9, z0 + dz, fab);
    }
    // Dettagli realismo: assi banco alternate, pannello frontale con diagonali,
    // controventi pali, bordo tettoia smerlato, merci a mucchi, cartello, sacchi.
    for (int dx = 0; dx < 9; dx++) {
        decoPaint(x0 + dx, baseY + 3, z0, (dx & 1) ? WOOD_LIGHT : WOOD);
        decoPaint(x0 + dx, baseY + 3, z0 + 1, (dx & 1) ? WOOD : WOOD_WEATHERED);
        if (dx % 3 == 0) decoPaint(x0 + dx, baseY + 2, z0, WOOD_DARK);
    }
    decoLine(x0, baseY + 1, z0 - 1, x0 + 4, baseY + 3, z0 - 1, WOOD_DARK);
    decoLine(x0 + 8, baseY + 1, z0 - 1, x0 + 4, baseY + 3, z0 - 1, WOOD_DARK);
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) {
        int px = x0 + postX[a], pz = z0 + postZ[b];
        decoPaint(px, baseY + 8, pz, IRON);                    // staffa metallica
        decoSet(px, baseY + 11, pz, BRASS);                    // puntale
        int ix = (a == 0) ? 1 : -1, iz = (b == 0) ? 1 : -1;
        decoLine(px, baseY + 6, pz, px + ix * 2, baseY + 9, pz, WOOD_DARK); // controvento
        decoLine(px, baseY + 6, pz, px, baseY + 9, pz + iz * 2, WOOD_DARK);
    }
    for (int dx = -1; dx <= 9; dx++) if ((dx & 1) == 0) decoSet(x0 + dx, baseY + 8, z0 - 1, FABRIC_RED); // smerlo
    for (int dx = 1; dx < 8; dx += 2) { // mucchi merci: base larga + cima
        uint8_t item = (dx % 4 == 1) ? PRODUCE_RED : PRODUCE_YELLOW;
        decoSet(x0 + dx - 1, baseY + 4, z0 + 1, item);
        decoSet(x0 + dx, baseY + 5, z0, item);
        decoSet(x0 + dx, baseY + 4, z0 + 1, LEAVES_LIGHT);
    }
    // cartello appeso + catene lanterne
    decoBox(x0 + 3, baseY + 7, z0 - 1, x0 + 5, baseY + 8, z0 - 1, WOOD_LIGHT);
    decoPaint(x0 + 4, baseY + 7, z0 - 1, FABRIC_RED);
    decoLine(x0, baseY + 9, z0, x0, baseY + 8, z0, IRON);
    decoSet(x0, baseY + 7, z0, LANTERN); decoSet(x0 + 8, baseY + 7, z0, LANTERN);
    decoBox(x0 + 7, baseY + 1, z0 + 3, x0 + 8, baseY + 2, z0 + 4, FABRIC_WHITE); // sacco
    decoPaint(x0 + 7, baseY + 3, z0 + 3, ROPE);
    // casse e barili sotto il banco
    placeCrate(x0 + 1, baseY, z0 + 3);
    placeBarrel(x0 + 5, baseY, z0 + 3);
    gStallSpot = Vector2{(float)x0 + 4.0f, (float)z0 + 2.0f}; gStallSpotOk = true;
    addDetailAnchor(ANCHOR_STALL, gStallSpot.x, gStallSpot.y, baseY);
    // lanterne calde ai pali davanti
    addLight(Vector3{ (x0 + 0.5f) * CUBE_SIZE, (float)(baseY + 8) * CUBE_SIZE, (z0 + 0.5f) * CUBE_SIZE }, Color{ 255, 196, 108, 255 }, 3.4f, 0.9f, LIGHT_LANTERN, 1.1f, 9.0f);
    addLight(Vector3{ (x0 + 8.5f) * CUBE_SIZE, (float)(baseY + 8) * CUBE_SIZE, (z0 + 0.5f) * CUBE_SIZE }, Color{ 255, 196, 108, 255 }, 3.4f, 0.9f, LIGHT_LANTERN, 3.7f, 9.0f);
    circleOcc(x0 + 4, z0 + 2, 6, true);
    decoStats.stalls++;
    decoStats.landmarks++;
}

// Capanna del villaggio: muri in legno, tetto rosso a gradini, porta, finestre
// emissive e camino con fumo. Fondazione in pietra che riempie il dislivello.
static void placeHut(int x0, int z0, int baseY, uint32_t seed) {
    const int W = 13, D = 11, wallH = 9;
    // fondazione e pavimento in legno
    for (int dz = 0; dz < D; dz++) for (int dx = 0; dx < W; dx++) {
        int tx = x0 + dx, tz = z0 + dz;
        int ty = heightMap[mapIdx(tx, tz)];
        for (int y = ty + 1; y < baseY; y++) decoSet(tx, y, tz, ROCK);
        decoSet(tx, baseY, tz, WOOD);
    }
    // muri perimetrali con vano porta (sud, 3x5) e finestre emissive 2x2
    int doorA = W / 2 - 1, doorB = doorA + 2;
    for (int dz = 0; dz < D; dz++) for (int dx = 0; dx < W; dx++) {
        bool perim = (dx == 0 || dx == W - 1 || dz == 0 || dz == D - 1);
        if (!perim) continue;
        bool corner = (dx == 0 || dx == W - 1) && (dz == 0 || dz == D - 1);
        for (int y = 1; y <= wallH; y++) {
            if (dz == 0 && dx >= doorA && dx <= doorB && y <= 5) continue;
            bool window = false;
            if (dz == 0 && (dx == 2 || dx == 3 || dx == 9 || dx == 10) && (y >= 3 && y <= 7)) window = true;
            if (dz == D - 1 && (dx == 4 || dx == 5 || dx == 7 || dx == 8) && (y >= 3 && y <= 7)) window = true;
            if ((dx == 0 || dx == W - 1) && (dz == 4 || dz == 5 || dz == 6) && (y >= 3 && y <= 7)) window = true;
            if (window) {
                // Vetro ambra a gradiente: nucleo crema in basso, ambra
                // pieno al centro, bordo piu' scuro sotto la gronda.
                uint8_t pane = (y <= 4) ? WINDOW_CORE : ((y <= 6) ? WINDOW_AMBER : WINDOW_GLOW);
                if ((dx + dz) % 2 == 0 && y == 5) pane = WINDOW_CORE;
                decoSet(x0 + dx, baseY + y, z0 + dz, pane); continue;
            }
            // Intelaiatura a vista: montanti ogni 4 celle + traversa mediana,
            // intonaco con macchie rade (niente puntini casuali)
            bool timber = corner || (y == 5) || (dz == 0 && dx % 4 == 0) || (dz == D - 1 && dx % 4 == 0)
                       || (dx == 0 && dz % 4 == 0) || (dx == W - 1 && dz % 4 == 0);
            uint8_t mat = timber ? WOOD_DARK
                        : ((y == 1) ? STONE_BRICK
                        : ((hash3D(x0 + dx, baseY + y, z0 + dz, seed + 57u) < 0.14f) ? PLASTER_WORN : PLASTER));
            decoSet(x0 + dx, baseY + y, z0 + dz, mat);
        }
    }
    // cornice della porta in legno scuro
    for (int y = 1; y <= 6; y++) { decoSet(x0 + doorA - 1, baseY + y, z0, WOOD_DARK); decoSet(x0 + doorB + 1, baseY + y, z0, WOOD_DARK); }
    for (int dx = doorA - 1; dx <= doorB + 1; dx++) decoSet(x0 + dx, baseY + 6, z0, WOOD_DARK);
    // tetto rosso a gradini (piramide tronca piena)
    int roofY = baseY + wallH + 1;
    for (int layer = 0; layer < 7; layer++) {
        int xa = x0 - 1 + layer, xb = x0 + W - layer;
        int za = z0 - 1 + layer, zb = z0 + D - layer;
        if (xa > xb || za > zb) break;
        for (int z = za; z <= zb; z++) for (int x = xa; x <= xb; x++) decoSet(x, roofY + layer, z, ((x + z + layer) % 4 == 0) ? ROOF_DARK : ROOF_RED);
    }
    // camino in pietra sopra il tetto
    int chX = x0 + 2, chZ = z0 + D - 4;
    for (int y = roofY + 1; y <= roofY + 8; y++) for (int dz = 0; dz < 2; dz++) for (int dx = 0; dx < 2; dx++) {
        uint8_t cm = (y == roofY + 8) ? ROCK_DARK : ((hash3D(chX + dx, y, chZ + dz, seed + 3u) < 0.5f) ? ROCK : CLIFF);
        decoSet(chX + dx, y, chZ + dz, cm);
    }
    // Dettagli realismo casa: travi a vista, controventi, porta a assi con
    // cerniere/maniglia, telai finestre con fioriere, gronda, colmo, camino
    // con cappello, legnaia, lanterna porta, rampicante, intonaco consumato.
    for (int dx = 0; dx < W; dx++) {
        decoPaint(x0 + dx, baseY + wallH, z0, WOOD_DARK);
        decoPaint(x0 + dx, baseY + wallH, z0 + D - 1, WOOD_DARK);
        decoPaint(x0 + dx, baseY + 2, z0, (dx % 3 == 0) ? WOOD_DARK : PLASTER_WORN);
        if (hash3D(x0 + dx, baseY + 3, z0, seed + 51u) < 0.30f) decoPaint(x0 + dx, baseY + 3, z0, PLASTER_WORN);
        if (hash3D(x0 + dx, baseY + 7, z0, seed + 53u) < 0.22f) decoPaint(x0 + dx, baseY + 7, z0, PLASTER_WORN);
    }
    for (int dz = 0; dz < D; dz++) {
        decoPaint(x0, baseY + wallH, z0 + dz, WOOD_DARK);
        decoPaint(x0 + W - 1, baseY + wallH, z0 + dz, WOOD_DARK);
    }
    // controventi diagonali angoli frontali
    decoLine(x0 + 1, baseY + 6, z0 - 1, x0 + 3, baseY + 9, z0 - 1, WOOD_DARK);
    decoLine(x0 + W - 2, baseY + 6, z0 - 1, x0 + W - 4, baseY + 9, z0 - 1, WOOD_DARK);
    // porta a assi verticali con fasce ferro, maniglia ottone, gradino pietra
    for (int dx = doorA; dx <= doorB; dx++) for (int y = 1; y <= 5; y++)
        decoSet(x0 + dx, baseY + y, z0, (dx == doorA + 1) ? WOOD_LIGHT : WOOD);
    for (int dx = doorA; dx <= doorB; dx++) {
        decoPaint(x0 + dx, baseY + 2, z0, IRON);
        decoPaint(x0 + dx, baseY + 5, z0, IRON);
    }
    decoPaint(x0 + doorB, baseY + 3, z0, BRASS);
    decoBox(x0 + doorA - 1, baseY, z0 - 2, x0 + doorB + 1, baseY, z0 - 1, STONE_LIGHT);
    decoPaint(x0 + doorA, baseY, z0 - 1, STONE_WORN);
    // telai finestre: croce legno, davanzale, fioriera con fiori
    const int winX[4] = {2, 3, 9, 10};
    for (int i = 0; i < 4; i += 2) {
        int wx = x0 + winX[i];
        decoBox(wx - 1, baseY + 3, z0 - 1, wx + 2, baseY + 3, z0 - 1, WOOD_DARK); // davanzale
        decoSet(wx, baseY + 4, z0 - 1, LEAVES); decoSet(wx + 1, baseY + 4, z0 - 1, FLOWER_RED);
        decoPaint(wx, baseY + 6, z0, WOOD_DARK); decoPaint(wx + 1, baseY + 6, z0, WOOD_DARK);
    }
    // grondaia + colmo tetto + tegole alternate sui bordi
    for (int dx = -1; dx <= W; dx++) {
        decoPaint(x0 + dx, roofY, z0 - 1, TILE_DARK);
        decoPaint(x0 + dx, roofY, z0 + D, TILE_DARK);
        if ((dx & 1) == 0) decoPaint(x0 + dx, roofY + 1, z0, TILE_LIGHT);
    }
    for (int dx = 4; dx <= W - 5; dx++) decoSet(x0 + dx, roofY + 7, z0 + D / 2, TILE_DARK);
    // camino: cappello pietra, fascia ferro, fuliggine
    decoBox(chX - 1, roofY + 9, chZ - 1, chX + 2, roofY + 9, chZ + 2, STONE_WORN);
    decoPaint(chX, roofY + 7, chZ, ASH); decoPaint(chX + 1, roofY + 8, chZ, IRON);
    // legnaia laterale: tronchi accatastati con teste chiare
    for (int ly = 1; ly <= 3; ly++) for (int lz = 0; lz < 4; lz++) {
        decoSet(x0 + W + 1, baseY + ly, z0 + 2 + lz, ((ly + lz) & 1) ? BARK : WOOD);
        decoPaint(x0 + W + 1, baseY + ly, z0 + 2 + lz, ((ly + lz) & 1) ? WOOD_LIGHT : BARK);
    }
    decoBox(x0 + W + 1, baseY + 4, z0 + 1, x0 + W + 1, baseY + 4, z0 + 6, TILE_DARK);
    // lanterna accanto alla porta + rampicante angolo
    decoLine(x0 + doorB + 2, baseY + 7, z0 - 1, x0 + doorB + 2, baseY + 6, z0 - 1, IRON);
    decoSet(x0 + doorB + 2, baseY + 5, z0 - 1, LANTERN);
    decoSet(x0 + doorB + 2, baseY + 4, z0 - 1, IRON);
    placeVineStrand(x0, baseY + wallH, z0 - 1, 6);
    placeVineStrand(x0 + 1, baseY + wallH - 2, z0 - 1, 4);
    // Reference finestre/stile: vetri incassati in telai scuri sporgenti,
    // davanzali in pietra, base muraria, cantonali e gronda legno/tegole.
    // Il telaio esterno crea l'incasso senza cambiare impronta/percorso.
    auto windowFrameFrontBack = [&](int wx, int wz, int outZ) {
        for (int y = 2; y <= 8; y++) {
            decoSet(wx - 1, baseY + y, wz + outZ, WOOD_DARK);
            decoSet(wx + 2, baseY + y, wz + outZ, WOOD_DARK);
        }
        for (int dx = -1; dx <= 2; dx++) {
            decoSet(wx + dx, baseY + 8, wz + outZ, WOOD_DARK);
            decoSet(wx + dx, baseY + 2, wz + outZ, STONE_LIGHT);
        }
        decoPaint(wx, baseY + 5, wz + outZ, WOOD_DARK);
        decoPaint(wx + 1, baseY + 5, wz + outZ, WOOD_DARK);
    };
    windowFrameFrontBack(x0 + 2, z0, -1);
    windowFrameFrontBack(x0 + 9, z0, -1);
    windowFrameFrontBack(x0 + 4, z0 + D - 1, 1);
    windowFrameFrontBack(x0 + 7, z0 + D - 1, 1);
    for (int side = 0; side < 2; side++) {
        int wx = side ? x0 + W - 1 : x0;
        int outX = side ? 1 : -1;
        for (int y = 2; y <= 8; y++) {
            decoSet(wx + outX, baseY + y, z0 + 3, WOOD_DARK);
            decoSet(wx + outX, baseY + y, z0 + 7, WOOD_DARK);
        }
        for (int dz = 3; dz <= 7; dz++) {
            decoSet(wx + outX, baseY + 8, z0 + dz, WOOD_DARK);
            decoSet(wx + outX, baseY + 2, z0 + dz, STONE_LIGHT);
        }
        decoPaint(wx + outX, baseY + 5, z0 + 5, WOOD_DARK);
    }
    for (int dx = 0; dx < W; dx++) {
        decoPaint(x0 + dx, baseY + 1, z0, STONE_BRICK);
        decoPaint(x0 + dx, baseY + 1, z0 + D - 1, STONE_BRICK);
        decoPaint(x0 + dx, baseY + wallH, z0 - 1, WOOD_DARK);
        decoPaint(x0 + dx, baseY + wallH, z0 + D, WOOD_DARK);
    }
    for (int dz = 0; dz < D; dz++) {
        decoPaint(x0, baseY + 1, z0 + dz, STONE_BRICK);
        decoPaint(x0 + W - 1, baseY + 1, z0 + dz, STONE_BRICK);
    }
    for (int y = 2; y <= wallH; y += 2) {
        decoPaint(x0, baseY + y, z0, STONE_LIGHT);
        decoPaint(x0 + W - 1, baseY + y, z0, STONE_LIGHT);
        decoPaint(x0, baseY + y, z0 + D - 1, STONE_LIGHT);
        decoPaint(x0 + W - 1, baseY + y, z0 + D - 1, STONE_LIGHT);
    }
    // Ciuffi vegetazione sotto gronda, come nelle facciate reference.
    decoSet(x0 + 1, baseY + 8, z0 - 1, LEAVES);
    decoSet(x0 + W - 2, baseY + 8, z0 - 1, LEAVES_DARK);
    decoSet(x0 + 5, baseY + 8, z0 - 1, LEAVES_LIGHT);
    gHutSpot = Vector2{(float)x0 + W * 0.5f, (float)z0 + D * 0.5f}; gHutSpotOk = true;
    addDetailAnchor(ANCHOR_HUT, gHutSpot.x, gHutSpot.y, baseY);
    Vector3 smokePos = { (chX + 1.0f) * CUBE_SIZE, (float)(roofY + 10) * CUBE_SIZE, (chZ + 1.0f) * CUBE_SIZE };
    staticEmitters.push_back(StaticEmitter{ smokePos, PART_SMOKE, 0.5f });
    // luci calde delle finestre (fronte e lato)
    addLight(Vector3{ (x0 + 2.5f) * CUBE_SIZE, (float)(baseY + 5) * CUBE_SIZE, (float)(z0 - 2) * CUBE_SIZE }, Color{ 255, 176, 82, 255 }, 4.6f, 1.05f, LIGHT_WINDOW, 0.7f, 0.0f);
    addLight(Vector3{ (x0 + 9.5f) * CUBE_SIZE, (float)(baseY + 5) * CUBE_SIZE, (float)(z0 - 2) * CUBE_SIZE }, Color{ 255, 176, 82, 255 }, 4.6f, 1.05f, LIGHT_WINDOW, 2.1f, 0.0f);
    addLight(Vector3{ (float)(x0 + W + 1) * CUBE_SIZE, (float)(baseY + 5) * CUBE_SIZE, (z0 + 5.0f) * CUBE_SIZE }, Color{ 255, 176, 82, 255 }, 4.2f, 0.95f, LIGHT_WINDOW, 3.0f, 0.0f);
    addLight(Vector3{ (x0 + W * 0.5f) * CUBE_SIZE, (float)(baseY + 5) * CUBE_SIZE, (float)(z0 + D + 1) * CUBE_SIZE }, Color{ 255, 176, 82, 255 }, 4.2f, 0.9f, LIGHT_WINDOW, 4.0f, 0.0f);
    circleOcc(x0 + W / 2, z0 + D / 2, 10, true);
    decoStats.huts++;
    decoStats.landmarks++;
}


// --- Asset catalogo v2 integrati: scala in celle terreno.
// Player alto 2*0.04/0.017 = 4,7 celle: pozzo ~1,5 player, tenda ~1,7,
// statua ~3, arco ~3,4, torcia/lampione ~1,3, oggetti piccoli <1 player.
static void placeWell(int cx, int cz, int baseY, uint32_t seed) {
    for (int dz=-4;dz<=4;dz++) for(int dx=-4;dx<=4;dx++){
        float d=hypotf((float)dx,(float)dz); int tx=cx+dx,tz=cz+dz;
        int ty=heightMap[mapIdx(tx,tz)];
        for(int y=ty+1;y<baseY;y++) decoSet(tx,y,tz,ROCK_DARK);
        if(d<=4.2f) decoSet(tx,baseY,tz,((dx+dz)%3==0)?MOSS:STONE_BRICK);
        if(d>2.6f&&d<=4.2f) for(int y=1;y<=3;y++) decoSet(tx,baseY+y,tz,((dx+dz+y)%4==0)?MOSS:STONE_BRICK);
        if(d<=2.6f) decoSet(tx,baseY+2,tz,WATER);
    }
    for(int sx=-1;sx<=1;sx+=2) for(int y=1;y<=8;y++) decoSet(cx+sx*4,baseY+y,cz,WOOD_DARK);
    for(int dx=-5;dx<=5;dx++) decoSet(cx+dx,baseY+8,cz,WOOD_DARK);
    for(int layer=0;layer<3;layer++) for(int dz=-3+layer;dz<=3-layer;dz++) for(int dx=-6+layer;dx<=6-layer;dx++)
        decoSet(cx+dx,baseY+9+layer,cz+dz,((dx+dz)%4==0)?ROOF_DARK:ROOF_RED);
    for(int y=4;y<=7;y++) decoSet(cx,baseY+y,cz,ROPE);
    decoSet(cx,baseY+3,cz,WOOD); decoSet(cx+1,baseY+3,cz,WOOD_DARK); decoSet(cx-1,baseY+3,cz,WOOD_DARK);
    // Dettagli: bordo pietra chiara consumata, giunti malta, controventi,
    // tamburo avvolgicorda con manovella, secchio con acqua, abbeveratoio.
    for(int dz=-4;dz<=4;dz++) for(int dx=-4;dx<=4;dx++){
        float d=hypotf((float)dx,(float)dz);
        if(d>2.6f&&d<=4.2f){
            decoPaint(cx+dx,baseY+3,cz+dz,((dx+dz)%3==0)?STONE_WORN:STONE_LIGHT);
            if(((dx-dz)%4)==0) decoPaint(cx+dx,baseY+2,cz+dz,MORTAR);
            if(hash3D(cx+dx,baseY+1,cz+dz,seed+61u)<0.25f) decoPaint(cx+dx,baseY+1,cz+dz,MOSS);
        }
        if(d<=2.6f) decoPaint(cx+dx,baseY+2,cz+dz,WATER_DEEP);
    }
    for(int sx=-1;sx<=1;sx+=2){
        decoLine(cx+sx*4,baseY+5,cz,cx+sx*2,baseY+8,cz,WOOD_DARK);
        decoPaint(cx+sx*4,baseY+8,cz,IRON);
        decoSet(cx+sx*4,baseY+12,cz,BRASS);
    }
    for(int dx=-2;dx<=2;dx++) decoPaint(cx+dx,baseY+8,cz,(dx&1)?ROPE:WOOD_LIGHT); // tamburo
    decoLine(cx+5,baseY+8,cz,cx+6,baseY+8,cz,IRON);       // manovella
    decoLine(cx+6,baseY+8,cz,cx+6,baseY+6,cz,IRON);
    decoSet(cx+6,baseY+5,cz,WOOD_LIGHT);
    decoPaint(cx,baseY+3,cz,WATER);                        // acqua nel secchio
    decoPaint(cx-1,baseY+3,cz,IRON); decoPaint(cx+1,baseY+3,cz,IRON);
    for(int dx=-6;dx<=6;dx++) if((dx&1)==0) decoPaint(cx+dx,baseY+9,cz-3,TILE_LIGHT);
    decoBox(cx-3,baseY+1,cz+6,cx+3,baseY+1,cz+7,WOOD_DARK); // abbeveratoio
    decoBox(cx-2,baseY+2,cz+6,cx+2,baseY+2,cz+7,WATER);
    gWellSpot=Vector2{(float)cx,(float)cz}; gWellSpotOk=true;
    addDetailAnchor(ANCHOR_WELL, (float)cx, (float)cz, baseY);
    circleOcc(cx,cz,6,true); decoStats.landmarks++;
}
static void placeTent(int cx,int cz,int baseY,uint32_t seed){
    for(int dz=-5;dz<=5;dz++) for(int dx=-6;dx<=6;dx++){
        int tx=cx+dx,tz=cz+dz,ty=heightMap[mapIdx(tx,tz)];
        for(int y=ty+1;y<baseY;y++) decoSet(tx,y,tz,PATH_DIRT);
        decoSet(tx,baseY,tz,FARM_SOIL);
        int h=8-abs(dz);
        if(h>0&&(abs(dx)==6||abs(dz)==5||dz==0)){
            for(int y=1;y<=h;y++){
                if(dz==-5&&abs(dx)<=1&&y<=5) continue;
                decoSet(tx,baseY+y,tz,(dx%4==0)?FABRIC_GREEN:((hash3D(tx,baseY+y,tz,seed+73u)<0.06f)?FABRIC_WHITE:CLOTH_BLUE));
            }
        }
    }
    for(int dx=-6;dx<=6;dx++) decoSet(cx+dx,baseY+9,cz,WOOD_DARK);
    decoSet(cx+4,baseY+1,cz+3,CLAY); decoSet(cx+4,baseY+2,cz+3,LEAVES_LIGHT);
    // Dettagli: cuciture/toppe tessuto, pali con puntale, tiranti con picchetti,
    // lembi ingresso arrotolati, lanterna interna, giaciglio e zaino fuori.
    for(int dx=-6;dx<=6;dx+=3) for(int y=1;y<=8-abs(0);y++) decoPaint(cx+dx,baseY+y,cz+5,FABRIC_GREEN);
    for(int i=0;i<6;i++){
        int px=cx-5+(int)(hash3D(cx+i,baseY,cz,seed+71u)*10.0f);
        decoPaint(px,baseY+2+(i%3),cz-5,(i%2)?FABRIC_PURPLE:FABRIC_GREEN); // toppe
    }
    decoSet(cx-7,baseY+9,cz,BRASS); decoSet(cx+7,baseY+9,cz,BRASS);
    decoSet(cx,baseY+10,cz,WOOD_DARK); decoSet(cx+1,baseY+10,cz,FABRIC_RED); // bandierina
    decoSet(cx+2,baseY+10,cz,FABRIC_RED);
    for(int sx=-1;sx<=1;sx+=2) for(int sz=-1;sz<=1;sz+=2){
        decoSagLine(cx+sx*6,baseY+7,cz+sz*5,cx+sx*10,baseY+1,cz+sz*8,0.7f,ROPE);
        decoSet(cx+sx*10,baseY+1,cz+sz*8,WOOD_DARK); decoSet(cx+sx*10,baseY+2,cz+sz*8,IRON);
    }
    for(int y=1;y<=5;y++){ decoSet(cx-2,baseY+y,cz-6,CLOTH_BLUE); decoSet(cx+2,baseY+y,cz-6,FABRIC_GREEN); }
    decoSet(cx,baseY+6,cz-4,LANTERN); decoLine(cx,baseY+8,cz-2,cx,baseY+7,cz-4,IRON);
    addLight(Vector3{(cx+.5f)*CUBE_SIZE,(baseY+6)*CUBE_SIZE,(cz-4)*CUBE_SIZE},
             Color{255,196,108,255},2.8f,.8f,LIGHT_LANTERN,2.9f,2.f);
    decoBox(cx-5,baseY+1,cz-8,cx-3,baseY+2,cz-7,LEATHER);   // zaino
    decoPaint(cx-4,baseY+3,cz-8,ROPE);
    decoBox(cx+3,baseY+1,cz-8,cx+6,baseY+1,cz-7,FABRIC_PURPLE); // giaciglio
    decoPaint(cx+3,baseY+2,cz-8,FABRIC_WHITE);
    gTentSpot=Vector2{(float)cx,(float)cz}; gTentSpotOk=true;
    addDetailAnchor(ANCHOR_TENT, (float)cx, (float)cz, baseY);
    circleOcc(cx,cz,7,true); decoStats.landmarks++;
}
static void placeOven(int cx,int cz,int baseY,uint32_t seed){
    for(int dz=-3;dz<=3;dz++) for(int dx=-3;dx<=3;dx++){
        float d=hypotf((float)dx,(float)dz); if(d>3.6f) continue;
        int tx=cx+dx,tz=cz+dz,ty=heightMap[mapIdx(tx,tz)];
        for(int y=ty+1;y<baseY;y++) decoSet(tx,y,tz,ROCK_DARK);
        int h=(d<1.6f)?6:((d<2.7f)?5:3);
        for(int y=0;y<=h;y++){
            if(dz==-3&&abs(dx)<=1&&y>=1&&y<=3) continue;
            decoSet(tx,baseY+y,tz,((dx+dz+y)%4==0)?CLAY:STONE_BRICK);
        }
    }
    decoSet(cx,baseY+1,cz-2,EMBER); decoSet(cx,baseY+2,cz-2,LAVA);
    for(int y=6;y<=9;y++) decoSet(cx+2,baseY+y,cz+2,(y%2)?STONE_BRICK:STONE_WORN);
    // Dettagli: arco bocca in mattoni radiali, focolare con tronchi/brace/cenere,
    // cappa camino, legnaia, pala e piano lavoro con pagnotte.
    for(int dx=-2;dx<=2;dx++){
        decoPaint(cx+dx,baseY+4,cz-3,(dx&1)?TILE_LIGHT:CLAY);
        decoPaint(cx+dx,baseY+5,cz-3,(dx&1)?CLAY:TILE_DARK);
    }
    decoPaint(cx-2,baseY+3,cz-3,STONE_LIGHT); decoPaint(cx+2,baseY+3,cz-3,STONE_LIGHT);
    decoSet(cx-1,baseY+1,cz-3,BARK); decoSet(cx+1,baseY+1,cz-3,BARK);
    decoPaint(cx,baseY+1,cz-3,ASH);
    decoBox(cx+1,baseY+10,cz+1,cx+3,baseY+10,cz+3,STONE_WORN);
    staticEmitters.push_back(StaticEmitter{Vector3{(cx+2.5f)*CUBE_SIZE,(float)(baseY+11)*CUBE_SIZE,(cz+2.5f)*CUBE_SIZE},PART_SMOKE,0.4f});
    for(int ly=1;ly<=3;ly++) for(int lz=0;lz<3;lz++)
        decoSet(cx-5,baseY+ly,cz-1+lz,((ly+lz)&1)?BARK:WOOD_LIGHT);
    decoBox(cx+4,baseY+2,cz-3,cx+7,baseY+2,cz-2,WOOD_LIGHT); // piano
    decoBox(cx+4,baseY+1,cz-3,cx+4,baseY+1,cz-2,WOOD_DARK);
    decoBox(cx+7,baseY+1,cz-3,cx+7,baseY+1,cz-2,WOOD_DARK);
    decoSet(cx+5,baseY+3,cz-3,HAY); decoSet(cx+6,baseY+3,cz-2,HAY); // pagnotte
    decoLine(cx+4,baseY+1,cz-5,cx+6,baseY+4,cz-4,WOOD_LIGHT); // pala
    decoSet(cx+7,baseY+5,cz-4,IRON);
    gOvenSpot=Vector2{(float)cx,(float)cz}; gOvenSpotOk=true;
    addDetailAnchor(ANCHOR_OVEN, (float)cx, (float)cz, baseY);
    addLight(Vector3{(cx+.5f)*CUBE_SIZE,(baseY+2)*CUBE_SIZE,(cz-3)*CUBE_SIZE},Color{255,150,70,255},4.8f,1.15f,LIGHT_LAVA,1.2f,0.f);
    circleOcc(cx,cz,5,true); decoStats.landmarks++;
}
static void placeStatue(int cx,int cz,int baseY,uint32_t seed){
    for(int dz=-3;dz<=3;dz++) for(int dx=-3;dx<=3;dx++){
        int tx=cx+dx,tz=cz+dz,ty=heightMap[mapIdx(tx,tz)];
        for(int y=ty+1;y<baseY;y++) decoSet(tx,y,tz,ROCK_DARK);
        decoSet(tx,baseY,tz,STONE_BRICK);
        if(abs(dx)<=2&&abs(dz)<=2) decoSet(tx,baseY+1,tz,((dx+dz)%3==0)?MOSS:ROCK);
    }
    for(int y=2;y<=7;y++) for(int dz=-1;dz<=1;dz++) for(int dx=-1;dx<=1;dx++)
        decoSet(cx+dx,baseY+y,cz+dz,((dx+y)%4==0)?MOSS:STONE_BRICK);
    for(int y=8;y<=11;y++) for(int dz=-2;dz<=1;dz++) for(int dx=-2;dx<=2;dx++)
        if(!(abs(dx)==2&&y>10)) decoSet(cx+dx,baseY+y,cz+dz,((dx+dz+y)%5==0)?MOSS:ROCK);
    for(int y=12;y<=14;y++) for(int dz=-1;dz<=1;dz++) for(int dx=-1;dx<=1;dx++)
        decoSet(cx+dx,baseY+y,cz+dz,STONE_BRICK);
    decoSet(cx-1,baseY+13,cz-2,CRYSTAL_CYAN); decoSet(cx+1,baseY+13,cz-2,CRYSTAL_CYAN);
    for(int sx=-1;sx<=1;sx+=2){ for(int y=5;y<=10;y++) decoSet(cx+sx*3,baseY+y,cz,STONE_BRICK);
        decoSet(cx+sx*3,baseY+11,cz,LANTERN); }
    // Dettagli: gradini/targa ottone, pieghe veste, spada e scudo, corona,
    // crepe/muschio, bracieri laterali con brace.
    for(int dx=-3;dx<=3;dx++) decoPaint(cx+dx,baseY+1,cz-2,STONE_LIGHT);
    decoBox(cx-1,baseY+1,cz-3,cx+1,baseY+2,cz-3,BRASS);
    for(int y=2;y<=11;y++){ decoPaint(cx-1,baseY+y,cz-2,STONE_WORN);
                            decoPaint(cx+1,baseY+y,cz-2,STONE_LIGHT); }
    decoLine(cx+3,baseY+10,cz-1,cx+4,baseY+4,cz-1,IRON);   // spada
    decoSet(cx+4,baseY+3,cz-1,BRASS); decoSet(cx+3,baseY+11,cz-1,BRASS);
    decoBox(cx-4,baseY+5,cz-2,cx-3,baseY+9,cz-2,STONE_WORN); // scudo
    decoPaint(cx-4,baseY+7,cz-2,BRASS); decoPaint(cx-3,baseY+7,cz-2,CRYSTAL_CYAN);
    for(int dx=-1;dx<=1;dx++) decoSet(cx+dx,baseY+15,cz,STONE_WORN);
    decoSet(cx,baseY+16,cz,CRYSTAL_CYAN);
    for(int i=0;i<5;i++) decoPaint(cx-2+i,baseY+4+i,cz-2,MOSS);
    for(int sx=-1;sx<=1;sx+=2){
        decoBox(cx+sx*5-1,baseY+2,cz-3,cx+sx*5+1,baseY+2,cz-1,IRON);
        decoSet(cx+sx*5,baseY+3,cz-2,EMBER);
        addLight(Vector3{(cx+sx*5+.5f)*CUBE_SIZE,(baseY+3)*CUBE_SIZE,(cz-2)*CUBE_SIZE},
                 Color{255,150,70,255},2.4f,.75f,LIGHT_LAVA,sx>0?1.f:3.f,2.f);
    }
    gStatueSpot=Vector2{(float)cx,(float)cz}; gStatueSpotOk=true;
    addDetailAnchor(ANCHOR_STATUE, (float)cx, (float)cz, baseY);
    circleOcc(cx,cz,5,true); decoStats.landmarks++;
}
static void placeStoneArch(int cx,int cz,int baseY,uint32_t seed){
    for(int sx=-1;sx<=1;sx+=2) for(int dz=-1;dz<=1;dz++) for(int dx=-1;dx<=1;dx++){
        int tx=cx+sx*7+dx,tz=cz+dz,ty=heightMap[mapIdx(tx,tz)];
        for(int y=ty+1;y<baseY;y++) decoSet(tx,y,tz,ROCK_DARK);
        for(int y=0;y<=13;y++) decoSet(tx,baseY+y,tz,((dx+dz+y)%4==0)?MOSS:STONE_BRICK);
    }
    for(int dx=-8;dx<=8;dx++){ int lift=(int)roundf(3.f*(1.f-powf(dx/8.f,2.f)));
        for(int dz=-1;dz<=1;dz++) for(int y=0;y<3;y++)
            if(!((dx==-3||dx==4)&&y==0)) decoSet(cx+dx,baseY+14+lift+y,cz+dz,((dx+y)%5==0)?MOSS:STONE_BRICK); }
    decoSet(cx,baseY+18,cz,CRYSTAL_PURPLE);
    // Dettagli: basamenti/capitelli modanati, scanalature pilastri, chiave di
    // volta, conci alternati, crepe, rampicanti e lanterne appese.
    for(int sx=-1;sx<=1;sx+=2){
        for(int dz=-2;dz<=2;dz++) for(int dx=-2;dx<=2;dx++){
            decoSet(cx+sx*7+dx,baseY+1,cz+dz,STONE_LIGHT);
            decoSet(cx+sx*7+dx,baseY+13,cz+dz,STONE_WORN);
        }
        for(int y=2;y<=12;y++){
            decoPaint(cx+sx*7,baseY+y,cz-1,STONE_WORN);   // scanalatura centrale
            if(y%4==0) decoPaint(cx+sx*7-1,baseY+y,cz-1,MORTAR);
        }
        decoSagLine(cx+sx*7,baseY+13,cz-2,cx+sx*7,baseY+10,cz-2,0.0f,IRON);
        decoSet(cx+sx*7,baseY+9,cz-2,LANTERN);
        decoSet(cx+sx*7,baseY+8,cz-2,IRON);
        placeVineStrand(cx+sx*8,baseY+13,cz-2,5);
    }
    for(int dx=-8;dx<=8;dx+=2) decoPaint(cx+dx,baseY+16,cz-1,STONE_LIGHT);
    decoPaint(cx,baseY+17,cz-1,BRASS);                    // chiave di volta
    decoPaint(cx-4,baseY+15,cz-1,MOSS); decoPaint(cx+5,baseY+14,cz-1,MOSS);
    gArchSpot=Vector2{(float)cx,(float)cz}; gArchSpotOk=true;
    addDetailAnchor(ANCHOR_ARCH, (float)cx, (float)cz, baseY);
    circleOcc(cx-7,cz,3,true); circleOcc(cx+7,cz,3,true); decoStats.landmarks++;
}
static void placeGate(int cx,int cz,int baseY){
    for(int sx=-1;sx<=1;sx+=2) for(int y=0;y<=8;y++){
        int tx=cx+sx*5,ty=heightMap[mapIdx(tx,cz)];
        for(int yy=ty+1;yy<baseY;yy++) decoSet(tx,yy,cz,ROCK_DARK);
        decoSet(tx,baseY+y,cz,WOOD_DARK); decoSet(tx+sx,baseY+y,cz,WOOD);
    }
    for(int dx=-6;dx<=6;dx++) decoSet(cx+dx,baseY+9,cz,WOOD_DARK);
    for(int dx=-4;dx<=4;dx++) if(dx!=0){ decoSet(cx+dx,baseY+2,cz,WOOD); decoSet(cx+dx,baseY+5,cz,WOOD); }
    decoSet(cx,baseY+10,cz,LANTERN);
    // Dettagli cancello: diagonali, cerniere ferro, chiavistello, puntali
    decoLine(cx-4,baseY+2,cz-1,cx-1,baseY+5,cz-1,WOOD_DARK);
    decoLine(cx+4,baseY+2,cz-1,cx+1,baseY+5,cz-1,WOOD_DARK);
    for(int sx=-1;sx<=1;sx+=2){
        decoPaint(cx+sx*4,baseY+2,cz,IRON); decoPaint(cx+sx*4,baseY+5,cz,IRON);
        decoSet(cx+sx*5,baseY+10,cz,BRASS);
    }
    decoBox(cx-1,baseY+4,cz-1,cx+1,baseY+4,cz-1,IRON);
    decoSet(cx,baseY+11,cz,IRON);
    addDetailAnchor(ANCHOR_GATE, (float)cx, (float)cz, baseY);
    circleOcc(cx-5,cz,2,true); circleOcc(cx+5,cz,2,true); decoStats.landmarks++;
}
static void placeTorchPost(int x,int z,int topY,bool lamp){
    // Base pietra, palo con fasce, gabbia lanterna / torcia avvolta con fiamma
    decoSet(x,topY+1,z,STONE_WORN);
    for(int y=2;y<=6;y++) decoSet(x,topY+y,z,lamp?IRON:WOOD_DARK);
    decoPaint(x,topY+3,z,BRASS); decoPaint(x,topY+6,z,IRON);
    if(lamp){
        decoSet(x-1,topY+7,z,IRON); decoSet(x+1,topY+7,z,IRON);
        decoSet(x,topY+7,z-1,IRON); decoSet(x,topY+7,z+1,IRON);
        decoSet(x,topY+8,z,LANTERN);
        decoBox(x-1,topY+9,z-1,x+1,topY+9,z+1,IRON);
        decoSet(x,topY+10,z,BRASS);
    } else {
        decoSet(x,topY+7,z,LEATHER); decoPaint(x,topY+7,z,ROPE);
        decoSet(x,topY+8,z,EMBER); decoSet(x,topY+9,z,LAVA);
    }
    addLight(Vector3{(x+.5f)*CUBE_SIZE,(topY+8)*CUBE_SIZE,(z+.5f)*CUBE_SIZE},
             Color{255,190,100,255},2.8f,.85f,LIGHT_LANTERN,hash3D(x,0,z,991u)*6.f,2.f);
    occMark(x,z,true); decoStats.lanterns++;
}
static void placeSmallProps(int cx,int cz,int baseY,uint32_t seed){
    // sacco, pianta in vaso, cassa/barile gia' esistenti richiamati a scala player
    for(int y=1;y<=3;y++) for(int dz=0;dz<3;dz++) for(int dx=0;dx<3;dx++)
        if(!(y==3&&(dx!=1||dz!=1))) decoSet(cx+dx,baseY+y,cz+dz,(y==3)?HAY:FABRIC_WHITE);
    decoSet(cx+5,baseY+1,cz,CLAY); decoSet(cx+5,baseY+2,cz,CLAY);
    decoSet(cx+5,baseY+3,cz,LEAVES); decoSet(cx+4,baseY+4,cz,LEAVES_LIGHT);
    decoSet(cx+6,baseY+4,cz,FLOWER_PINK); decoSet(cx+5,baseY+5,cz,LEAVES_LIGHT);
    placeCrate(cx-5,baseY,cz+2); placeBarrel(cx+8,baseY,cz+3);
    addDetailAnchor(ANCHOR_SMALLPROPS, (float)cx + 2.0f, (float)cz + 2.0f, baseY);
    circleOcc(cx+1,cz+1,3,true);
}
// Ponte v3: SOLO su attraversamento vero (acqua/burrone/void tra due sponde).
// deckY = quota impalcato, dir = direzione attraversamento, len = lunghezza celle.
static void placeBridgeSpan(int sx, int sz, int deckY, int dirX, int dirZ, int len, uint32_t seed) {
    int px = -dirZ, pz = dirX; // perpendicolare
    for (int i = -2; i <= len + 1; i++) {
        int lift = (int)roundf(1.6f * sinf(3.14159f * std::clamp((float)i / (float)len, 0.0f, 1.0f)));
        for (int w = -2; w <= 2; w++) {
            int tx = sx + dirX * i + px * w, tz = sz + dirZ * i + pz * w;
            if (tx < 1 || tx >= WORLD_X - 1 || tz < 1 || tz >= WORLD_Z - 1) continue;
            // spalle in pietra alle due estremita' (appoggio sulle sponde)
            if (i < 0 || i > len - 1) {
                int ty = heightMap[mapIdx(tx, tz)];
                for (int y = ty + 1; y < deckY; y++) decoSet(tx, y, tz, (y % 3 == 0) ? MOSS : STONE_BRICK);
            }
            // piloni in acqua/burrone ogni ~7 celle, solo ai bordi
            if (i >= 0 && i < len && (i % 7 == 3) && abs(w) == 2) {
                int ty = heightMap[mapIdx(tx, tz)];
                int bottom = (shapeMask[mapIdx(tx, tz)] > 0.02f) ? ty + 1 : deckY - 14;
                for (int y = bottom; y < deckY + lift; y++) decoSet(tx, y, tz, ROCK_DARK);
            }
            decoSet(tx, deckY + lift, tz, ((i + w) % 3 == 0) ? WOOD_DARK : WOOD);
            if (abs(w) == 2) {
                decoSet(tx, deckY + lift + 2, tz, WOOD_DARK);
                if (i % 3 == 0) decoSet(tx, deckY + lift + 1, tz, WOOD_DARK);
            }
            occMark(tx, tz, false); // impalcato calpestabile, non blocca BFS
        }
    }
    // Dettagli ponte: assi alternate con giunti, travi laterali, pali con
    // cappello ottone, parapetto corda con freccia, controventi ai piloni.
    for (int i = -2; i <= len + 1; i++) {
        int lift = (int)roundf(1.6f * sinf(3.14159f * std::clamp((float)i / (float)len, 0.0f, 1.0f)));
        for (int w = -2; w <= 2; w++) {
            int tx = sx + dirX * i + px * w, tz = sz + dirZ * i + pz * w;
            if (abs(w) < 2) decoPaint(tx, deckY + lift, tz, ((i + w) & 1) ? WOOD_LIGHT : WOOD_WEATHERED);
            if (abs(w) == 2) decoPaint(tx, deckY + lift, tz, WOOD_DARK);
            if (i % 7 == 3 && abs(w) == 2) {
                decoPaint(tx, deckY + lift - 1, tz, STONE_LIGHT); // cappello pilone
                decoLine(tx, deckY + lift - 4, tz,
                         tx + dirX * 3, deckY + lift - 1, tz + dirZ * 3, WOOD_DARK);
            }
        }
        if (i % 4 == 1) for (int w = -2; w <= 2; w += 4) {
            int tx = sx + dirX * i + px * w, tz = sz + dirZ * i + pz * w;
            decoSet(tx, deckY + lift + 3, tz, BRASS);
        }
    }
    for (int w = -2; w <= 2; w += 4) {
        int prevI = -1;
        int prevLift = 0;
        for (int i = 3; i <= len; i += 4) {
            int lift = (int)roundf(1.6f * sinf(3.14159f * std::clamp((float)i / (float)len, 0.0f, 1.0f)));
            decoSagLine(sx + dirX * prevI + px * w, deckY + prevLift + 2, sz + dirZ * prevI + pz * w,
                        sx + dirX * i + px * w, deckY + lift + 2, sz + dirZ * i + pz * w, 0.8f, ROPE);
            prevI = i; prevLift = lift;
        }
    }
    // lanterne alle due testate
    const int ends[2] = { -1, len };
    for (int e = 0; e < 2; e++) {
        int tx = sx + dirX * ends[e] + px * 2, tz = sz + dirZ * ends[e] + pz * 2;
        decoSet(tx, deckY + 3, tz, LANTERN);
        decoSet(tx, deckY + 4, tz, IRON); decoSet(tx, deckY + 2, tz, IRON);
        addLight(Vector3{ (tx + 0.5f) * CUBE_SIZE, (float)(deckY + 3) * CUBE_SIZE, (tz + 0.5f) * CUBE_SIZE },
                 Color{ 255, 196, 108, 255 }, 3.2f, 0.9f, LIGHT_LANTERN, hash3D(tx, 0, tz, seed) * 6.0f, 2.0f);
    }
    gBridgeSpots.push_back(Vector2{ (float)(sx + dirX * len / 2), (float)(sz + dirZ * len / 2) });
    decoStats.bridges++;
    decoStats.landmarks++;
}

// Rovine nella foresta: due pilastri spezzati, capitelli, arco incompleto,
// muschio, rampicanti e un masso ai piedi
static void placeRuins(int cx, int cz, int baseY, uint32_t seed) {
    Rng rng = { seed ^ 0x7a1d50u };
    const int sep = 9;
    int pillarH[2] = { 0, 0 };
    for (int k = 0; k < 2; k++) {
        int side = (k == 0) ? -1 : 1;
        int px = cx + side * sep;
        int ph = (int)rng.range(6.0f, 15.0f);
        pillarH[k] = ph;
        for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
            int tx = px + dx, tz = cz + dz;
            int ty = std::max(1, heightMap[mapIdx(tx, tz)]);
            for (int y = ty + 1; y < baseY; y++) decoSet(tx, y, tz, ROCK_DARK);
            for (int y = 1; y <= ph; y++) {
                uint8_t pm = (hash3D(tx, baseY + y, tz, seed + 9u) < 0.20f) ? MOSS : ((y % 3 == 0) ? ROCK_DARK : ROCK);
                decoSet(tx, baseY + y, tz, pm);
            }
        }
        if (ph >= 9) {
            for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++) decoSet(px + dx, baseY + ph, cz + dz, ROCK_DARK);
        }
    }
    // arco incompleto: parte dal pilastro sinistro e si interrompe a meta'
    int archY = baseY + std::min(pillarH[0], pillarH[1]) + 1;
    if (pillarH[0] >= 9 && pillarH[1] >= 9) {
        for (int dx = -sep - 2; dx <= -2; dx++) for (int dz = -1; dz <= 1; dz++) {
            if (dx > -5 && hash3D(cx + dx, archY, cz + dz, seed + 23u) < 0.45f) continue; // blocchi mancanti
            uint8_t am = (hash3D(cx + dx, archY, cz + dz, seed + 19u) < 0.30f) ? MOSS : ROCK;
            decoSet(cx + dx, archY, cz + dz, am);
        }
        if (hash3D(cx, archY, cz, seed + 29u) < 0.6f) {
            for (int dz = -1; dz <= 1; dz++) decoSet(cx - 2, archY - 1, cz + dz, ROCK_DARK);
        }
    }
    // rampicanti pendenti davanti alle rovine
    for (int i = 0; i < 5; i++) {
        int vx = cx - sep + 1 + (int)rng.range(0.0f, (float)(sep * 2 - 2));
        int vy = baseY + std::max(3, std::min(pillarH[0], pillarH[1]) - (int)(hash3D(cx + vx, baseY, cz, seed + 31u) * 4.0f));
        placeVineStrand(vx, vy, cz - 2, 2 + (int)(hash3D(vx, vy, cz, seed + 33u) * 4.0f));
    }
    // Dettagli rovine: basamenti modanati, scanalature, conci caduti, crepe
    for (int k = 0; k < 2; k++) {
        int px = cx + ((k == 0) ? -sep : sep);
        for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++)
            decoSet(px + dx, baseY + 1, cz + dz, ((dx + dz) & 1) ? STONE_WORN : STONE_LIGHT);
        for (int y = 2; y <= pillarH[k]; y++) {
            decoPaint(px, baseY + y, cz - 1, STONE_WORN);
            if (y % 3 == 0) decoPaint(px - 1, baseY + y, cz - 1, MORTAR);
            if (hash3D(px, baseY + y, cz, seed + 77u) < 0.18f) decoPaint(px + 1, baseY + y, cz - 1, MOSS);
        }
    }
    decoBox(cx - 3, baseY + 1, cz + 3, cx - 1, baseY + 2, cz + 4, STONE_WORN); // concio caduto
    decoPaint(cx - 2, baseY + 2, cz + 3, MOSS);
    decoBox(cx + 4, baseY + 1, cz - 5, cx + 5, baseY + 1, cz - 4, STONE_LIGHT);
    // masso ai piedi delle rovine
    int bx = cx + 1, bz = cz + 4;
    if (terrainTopBlock(bx, bz) == SLOPE) placeBoulder(bx, bz, heightMap[mapIdx(bx, bz)], seed + 41u, 0.6f);
    addDetailAnchor(ANCHOR_RUINS, (float)cx, (float)cz, baseY);
    circleOcc(cx, cz, sep + 2, true);
    decoStats.ruins++;
    decoStats.landmarks++;
}

// Santuario del portale: piattaforma circolare a gradini, due pilastri,
// architrave, superficie viola emissiva, cristalli, lanterne e particelle
static void placePortalShrine(int cx, int cz, int baseY, uint32_t seed) {
    const int R = 13;
    // piattaforma a gradini con fondazione che riempie fino al terreno
    for (int dz = -R - 2; dz <= R + 2; dz++) for (int dx = -R - 2; dx <= R + 2; dx++) {
        float d = hypotf((float)dx, (float)dz);
        if (d > (float)R + 2.0f) continue;
        int tx = cx + dx, tz = cz + dz;
        if (tx < 1 || tx >= WORLD_X - 1 || tz < 1 || tz >= WORLD_Z - 1) continue;
        if (shapeMask[mapIdx(tx, tz)] < 0.5f) continue;
        int ty = std::max(1, heightMap[mapIdx(tx, tz)]);
        int step = (d > (float)R) ? 2 : ((d > (float)R - 2.0f) ? 1 : 0);
        int platY = baseY - step;
        if (platY <= ty) continue;
        for (int y = ty + 1; y < platY; y++) decoSet(tx, y, tz, ROCK_DARK);
        uint8_t sm = (hash3D(tx, platY, tz, seed + 3u) < 0.14f) ? MOSS : ((hash3D(tx, platY, tz, seed + 5u) < 0.45f) ? ROCK_DARK : ROCK);
        decoSet(tx, platY, tz, sm);
    }
    // due pilastri ai lati, con capitello, lanterna e cristalli viola
    for (int side = -1; side <= 1; side += 2) {
        int px = cx + side * 9;
        for (int y = 1; y <= 16; y++) for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
            uint8_t pm = (y <= 2) ? ROCK_DARK : (hash3D(px + dx, baseY + y, cz + dz, seed + 7u) < 0.20f ? MOSS : ((y % 4 == 0) ? ROCK_DARK : ROCK));
            decoSet(px + dx, baseY + y, cz + dz, pm);
        }
        for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++) decoSet(px + dx, baseY + 17, cz + dz, ROCK_DARK);
        decoSet(px, baseY + 10, cz - 2, LANTERN);
        decoSet(px, baseY + 11, cz - 2, LANTERN);
        Vector3 ll = { (px + 0.5f) * CUBE_SIZE, (float)(baseY + 11) * CUBE_SIZE, (float)(cz - 2) * CUBE_SIZE };
        addLight(ll, Color{ 255, 196, 108, 255 }, 3.6f, 0.95f, LIGHT_LANTERN, (side > 0) ? 1.3f : 4.1f, 9.0f);
        for (int k = 0; k < 4; k++) decoSet(px + side * 2, baseY + 1 + k, cz + 2, CRYSTAL_PURPLE);
        int vlen = 3 + (int)(hash3D(px, baseY, cz, seed + 11u) * 4.0f);
        placeVineStrand(px + side * 2, baseY + 17, cz - 2, vlen);
    }
    // architrave in pietra con muschio
    for (int dx = -11; dx <= 11; dx++) for (int dz = -1; dz <= 1; dz++) for (int y = 18; y <= 20; y++) {
        uint8_t am = (hash3D(cx + dx, baseY + y, cz + dz, seed + 13u) < 0.16f) ? MOSS : ROCK;
        if (y == 20) am = MOSS;
        if (hash3D(cx + dx, baseY + y, cz + dz, seed + 17u) < 0.12f) am = ROCK_DARK;
        decoSet(cx + dx, baseY + y, cz + dz, am);
    }
    // superficie del portale viola emissiva (7 x 11) e cristalli ai lati
    for (int dy = 3; dy <= 13; dy++) for (int dx = -3; dx <= 3; dx++) {
        // Gradiente portale: nucleo chiaro centro/basso, viola ai bordi/alto.
        bool core = (abs(dx) <= 1 && dy <= 10) || (abs(dx) <= 2 && dy <= 6);
        decoSet(cx + dx, baseY + dy, cz, core ? PORTAL_CORE : PORTAL);
    }
    for (int s = -1; s <= 1; s += 2) for (int k = 0; k < 5; k++) decoSet(cx + s * 5, baseY + 3 + k, cz - 1, CRYSTAL_PURPLE);
    // Dettagli portale: anello intarsiato piattaforma, modanature pilastri,
    // cornice interna ottone, rune emissive, bracieri, catene lanterne.
    for (int dz = -R; dz <= R; dz++) for (int dx = -R; dx <= R; dx++) {
        float d = hypotf((float)dx, (float)dz);
        if (d > 10.6f && d < 11.6f) decoPaint(cx + dx, baseY, cz + dz, BRASS);
        if (d > 7.6f && d < 8.4f && ((dx + dz) % 4 == 0)) decoPaint(cx + dx, baseY, cz + dz, CRYSTAL_PURPLE);
    }
    for (int side = -1; side <= 1; side += 2) {
        int px = cx + side * 9;
        for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++) {
            decoSet(px + dx, baseY + 1, cz + dz, STONE_LIGHT);
            decoSet(px + dx, baseY + 16, cz + dz, STONE_WORN);
        }
        for (int y = 2; y <= 15; y++) {
            decoPaint(px, baseY + y, cz - 1, STONE_WORN);
            if (y % 4 == 0) decoPaint(px - 1, baseY + y, cz - 1, MORTAR);
        }
        decoSagLine(px, baseY + 16, cz - 2, px, baseY + 12, cz - 2, 0.0f, IRON);
        decoBox(cx + side * 6 - 1, baseY + 2, cz - 5, cx + side * 6 + 1, baseY + 2, cz - 3, IRON);
        decoSet(cx + side * 6, baseY + 3, cz - 4, EMBER);
    }
    for (int dy = 2; dy <= 14; dy++) {
        decoSet(cx - 4, baseY + dy, cz, (dy % 3 == 0) ? CRYSTAL_PURPLE : STONE_WORN);
        decoSet(cx + 4, baseY + dy, cz, (dy % 3 == 1) ? CRYSTAL_PURPLE : STONE_WORN);
    }
    for (int dx = -4; dx <= 4; dx++) {
        decoSet(cx + dx, baseY + 14, cz, (dx == 0) ? BRASS : STONE_WORN);
        decoSet(cx + dx, baseY + 2, cz, STONE_LIGHT);
    }
    for (int dx = -11; dx <= 11; dx += 2) decoPaint(cx + dx, baseY + 18, cz - 1, STONE_LIGHT);
    decoPaint(cx, baseY + 19, cz - 1, BRASS);
    Vector3 pl = { (cx + 0.5f) * CUBE_SIZE, (float)(baseY + 8) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE };
    addLight(pl, Color{ 190, 112, 255, 255 }, 8.5f, 1.35f, LIGHT_PORTAL, 0.0f, 0.0f);
    // Reference portale: bracieri caldi e alone ambra su scale/pavimento.
    for (int side = -1; side <= 1; side += 2)
        addLight(Vector3{ (cx + side * 6 + 0.5f) * CUBE_SIZE, (float)(baseY + 4) * CUBE_SIZE, (float)(cz - 4) * CUBE_SIZE },
                 Color{ 255, 158, 64, 255 }, 5.2f, 1.15f, LIGHT_LANTERN, side > 0 ? 1.0f : 3.0f, 0.0f);
    addLight(Vector3{ (cx + 0.5f) * CUBE_SIZE, (float)(baseY + 3) * CUBE_SIZE, (float)(cz - 7) * CUBE_SIZE },
             Color{ 255, 190, 104, 255 }, 6.0f, 0.75f, LIGHT_WINDOW, 0.0f, 0.0f);
    staticEmitters.push_back(StaticEmitter{ pl, PART_PORTAL, 2.6f });
    addDetailAnchor(ANCHOR_PORTAL, (float)cx, (float)cz, baseY);
    circleOcc(cx, cz, R + 2, true);
    decoStats.portals++;
    decoStats.landmarks++;
}

// Altare di cristallo: base circolare a gradini, cristallo azzurro centrale
// emissivo a gradini, cristalli minori e luci/particelle
static void placeCrystalAltar(int cx, int cz, int baseY, uint32_t seed) {
    for (int step = 0; step < 3; step++) {
        int r = 9 - step * 2, y = baseY + step;
        for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dz * dz > r * r) continue;
            int tx = cx + dx, tz = cz + dz;
            int ty = std::max(1, heightMap[mapIdx(tx, tz)]);
            for (int yy = ty + 1; yy < y; yy++) decoSet(tx, yy, tz, ROCK_DARK);
            uint8_t sm = (hash3D(tx, y, tz, seed + (uint32_t)step * 3u) < 0.15f) ? MOSS : ((step == 2) ? ROCK_DARK : ROCK);
            decoSet(tx, y, tz, sm);
        }
    }
    // cristallo azzurro centrale: base 3x3, poi 1x1, punta spostata
    const int H = 22;
    for (int dy = 0; dy < H; dy++) {
        float t = (float)dy / (float)(H - 1);
        int span = (t < 0.22f) ? 1 : 0;
        for (int dz = -span; dz <= span; dz++) for (int dx = -span; dx <= span; dx++) {
            if (span == 1 && abs(dx) + abs(dz) > 1) continue; // base a croce
            decoSet(cx + dx, baseY + 3 + dy, cz + dz, CRYSTAL_BLUE);
        }
    }
    // cristalli ciano minori attorno
    for (int k = 0; k < 4; k++) {
        int oxs = (k & 1) ? 5 : -5, ozs = (k & 2) ? 5 : -5;
        int hh = 3 + (int)(hash3D(cx + oxs, baseY, cz + ozs, seed + 21u) * 3.0f);
        for (int dy = 0; dy < hh; dy++) decoSet(cx + oxs, baseY + 3 + dy, cz + ozs, CRYSTAL_CYAN);
    }
    // lanterne calde sul bordo
    decoSet(cx - 8, baseY + 1, cz, LANTERN); decoSet(cx + 8, baseY + 1, cz, LANTERN);
    // Dettagli altare: intarsio gradini, fasce ottone cristallo, schegge
    // secondarie, candele/offerte, lanterne in gabbia.
    for (int dz = -9; dz <= 9; dz++) for (int dx = -9; dx <= 9; dx++) {
        float d = hypotf((float)dx, (float)dz);
        if (d > 6.6f && d < 7.4f && ((dx - dz) % 3 == 0)) decoPaint(cx + dx, baseY + 2, cz + dz, BRASS);
        if (d > 8.4f && d < 9.2f) decoPaint(cx + dx, baseY, cz + dz, STONE_LIGHT);
    }
    for (int dy = 3; dy < H; dy += 6) decoPaint(cx, baseY + 3 + dy, cz - 1, BRASS);
    for (int k = 0; k < 6; k++) {
        float a = (float)k * 1.047f;
        int sx = cx + (int)roundf(cosf(a) * 4.0f), sz = cz + (int)roundf(sinf(a) * 4.0f);
        decoSet(sx, baseY + 3, sz, CRYSTAL_CYAN);
        decoSet(sx, baseY + 4, sz, (k & 1) ? CRYSTAL_BLUE : CRYSTAL_CYAN);
        decoSet(cx + (int)roundf(cosf(a) * 7.0f), baseY + 2, cz + (int)roundf(sinf(a) * 7.0f), LANTERN);
    }
    decoBox(cx - 3, baseY + 3, cz - 6, cx - 1, baseY + 3, cz - 5, BRASS); // ciotola offerte
    decoSet(cx - 2, baseY + 4, cz - 6, FLOWER_PINK);
    gAltarSpot = Vector2{(float)cx, (float)cz}; gAltarSpotOk = true;
    addDetailAnchor(ANCHOR_ALTAR, (float)cx, (float)cz, baseY);
    Vector3 al = { (cx + 0.5f) * CUBE_SIZE, (float)(baseY + 14) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE };
    addLight(al, Color{ 96, 180, 248, 255 }, 6.0f, 1.0f, LIGHT_ALTAR, 0.8f, 1.9f);
    staticEmitters.push_back(StaticEmitter{ al, PART_SPARK, 1.4f });
    addLight(Vector3{ (cx - 8 + 0.5f) * CUBE_SIZE, (float)(baseY + 2) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE }, Color{ 255, 196, 108, 255 }, 2.8f, 0.8f, LIGHT_LANTERN, 2.4f, 9.0f);
    addLight(Vector3{ (cx + 8 + 0.5f) * CUBE_SIZE, (float)(baseY + 2) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE }, Color{ 255, 196, 108, 255 }, 2.8f, 0.8f, LIGHT_LANTERN, 5.0f, 9.0f);
    circleOcc(cx, cz, 10, true);
    decoStats.altars++;
    decoStats.landmarks++;
}

// Mine props all'ingresso di una grotta montuosa: telaio in legno, binario,
// carrello, cassa, barile, cristalli ciano e lanterna. Piazzati di lato
// all'ingresso per non bloccare la bocca della grotta.
static void placeMineProps(const MountainCave& cave, uint32_t seed) {
    int ex = (int)cave.entrance.x, ez = (int)cave.entrance.y;
    float dx = (float)ex - cave.center.x, dz = (float)ez - cave.center.y;
    float dl = std::max(0.001f, hypotf(dx, dz));
    dx /= dl; dz /= dl;         // direzione montagna -> ingresso
    float px = -dz, pz = dx;    // perpendicolare
    for (int s = 0; s < 2; s++) {
        float side = (s == 0) ? 1.0f : -1.0f;
        int bx = (int)(ex + px * side * 20.0f + dx * 8.0f);
        int bz = (int)(ez + pz * side * 20.0f + dz * 8.0f);
        if (bx < 6 || bx >= WORLD_X - 6 || bz < 6 || bz >= WORLD_Z - 6) continue;
        size_t idx = mapIdx(bx, bz);
        if (shapeMask[idx] < 0.86f || decoOccupancy[idx] != 0 || pathMask[idx] > 0.01f) continue;
        if (terrainTopBlock(bx, bz) != SLOPE) continue;
        int ty = heightMap[idx];
        // telaio in legno: due montanti e traversa
        for (int k = -1; k <= 1; k += 2) {
            int fx = (int)roundf(bx + px * side * (float)k * 3.0f);
            int fz = (int)roundf(bz + pz * side * (float)k * 3.0f);
            if (terrainTopBlock(fx, fz) != SLOPE) continue;
            int fy = heightMap[mapIdx(fx, fz)];
            for (int y = 1; y <= 8; y++) decoSet(fx, fy + y, fz, WOOD_DARK);
            occMark(fx, fz, true);
        }
        int ly = ty + 8;
        for (int k = -3; k <= 3; k++) {
            int fx = (int)roundf(bx + px * side * (float)k);
            int fz = (int)roundf(bz + pz * side * (float)k);
            decoSet(fx, ly, fz, WOOD);
        }
        // binario: traversine in legno e due rotaie metalliche
        int ix = (int)roundf(-dx * 14.0f), iz = (int)roundf(-dz * 14.0f);
        for (int step = 0; step <= 20; step += 2) {
            int rx = bx + ix + (int)roundf(dx * (float)step);
            int rz = bz + iz + (int)roundf(dz * (float)step);
            for (int w = -1; w <= 1; w += 2) {
                int rrx = (int)roundf(rx + px * side * (float)w), rrz = (int)roundf(rz + pz * side * (float)w);
                if (terrainTopBlock(rrx, rrz) != SLOPE) continue;
                int rry = heightMap[mapIdx(rrx, rrz)];
                if (step % 4 == 0) decoSet(rrx, rry + 1, rrz, WOOD_DARK); // traversina
                decoSet(rrx, rry + 2, rrz, METAL_DARK);                   // rotaia
                occMark(rrx, rrz, true);
            }
        }
        // carrello minerario voxel sul binario
        int cx = bx + ix + (int)roundf(dx * 6.0f), cz = bz + iz + (int)roundf(dz * 6.0f);
        if (terrainTopBlock(cx, cz) == SLOPE) {
            int cy = heightMap[mapIdx(cx, cz)];
            for (int w = -1; w <= 1; w++) for (int u = -1; u <= 1; u++) {
                int mx = cx + (int)roundf(px * side * (float)w) + (int)roundf(dx * (float)u);
                int mz = cz + (int)roundf(pz * side * (float)w) + (int)roundf(dz * (float)u);
                decoSet(mx, cy + 2, mz, METAL_DARK); // fondo
                if (w != 0 || u != 0) { decoSet(mx, cy + 3, mz, METAL_DARK); decoSet(mx, cy + 4, mz, METAL_DARK); }
                occMark(mx, mz, true);
            }
        }
        // cassa, barile, cristalli ciano e lanterna
        int crX = bx - (int)roundf(dx * 4.0f) - (int)roundf(px * side * 4.0f);
        int crZ = bz - (int)roundf(dz * 4.0f) - (int)roundf(pz * side * 4.0f);
        if (terrainTopBlock(crX + 1, crZ + 1) == SLOPE) placeCrate(crX, heightMap[mapIdx(crX + 1, crZ + 1)], crZ);
        int brX = bx - (int)roundf(px * side * 5.0f), brZ = bz - (int)roundf(pz * side * 5.0f);
        if (terrainTopBlock(brX + 1, brZ + 1) == SLOPE) placeBarrel(brX, heightMap[mapIdx(brX + 1, brZ + 1)], brZ);
        placeCrystalCluster(bx - (int)roundf(dx * 2.0f) + (int)roundf(px * side * 4.0f),
                            bz - (int)roundf(dz * 2.0f) + (int)roundf(pz * side * 4.0f), seed + 71u, false, 0.7f, true);
        // Dettagli miniera: controventi telaio, carrello con ruote/assi/carico
        // minerale, piccone appoggiato, lanterna in gabbia con catena.
        for (int k = -1; k <= 1; k += 2) {
            int fx = (int)roundf(bx + px * side * (float)k * 3.0f);
            int fz = (int)roundf(bz + pz * side * (float)k * 3.0f);
            if (terrainTopBlock(fx, fz) == SLOPE) {
                int fy = heightMap[mapIdx(fx, fz)];
                decoLine(fx, fy + 5, fz,
                         (int)roundf(fx - px * side * 2.0f), ly, (int)roundf(fz - pz * side * 2.0f), WOOD_DARK);
                decoPaint(fx, fy + 8, fz, IRON);
            }
        }
        if (terrainTopBlock(cx, cz) == SLOPE) {
            int cy = heightMap[mapIdx(cx, cz)];
            for (int w = -1; w <= 1; w += 2) for (int u = -1; u <= 1; u += 2) {
                int mx = cx + (int)roundf(px * side * (float)w * 2.0f) + (int)roundf(dx * (float)u);
                int mz = cz + (int)roundf(pz * side * (float)w * 2.0f) + (int)roundf(dz * (float)u);
                decoSet(mx, cy + 1, mz, IRON);            // ruota
                decoPaint(mx, cy + 1, mz, BRASS);         // mozzo
            }
            decoSet(cx, cy + 5, cz, ORE);                 // carico minerale
            decoSet(cx + (int)roundf(dx), cy + 5, cz + (int)roundf(dz), CRYSTAL_CYAN);
            decoSet(cx - (int)roundf(px * side), cy + 5, cz - (int)roundf(pz * side), ORE);
            decoPaint(cx, cy + 4, cz, IRON);
        }
        decoLine(bx + 4, ty + 1, bz + 3, bx + 5, ty + 5, bz + 3, WOOD_LIGHT); // piccone
        decoLine(bx + 4, ty + 5, bz + 3, bx + 6, ty + 6, bz + 3, IRON);
        decoLine(bx + (int)roundf(px * side * 3.0f), ly, bz + (int)roundf(pz * side * 3.0f),
                 bx + (int)roundf(px * side * 3.0f), ly + 1, bz + (int)roundf(pz * side * 3.0f), IRON);
        gMineSpot = Vector2{(float)bx, (float)bz}; gMineSpotOk = true;
        addDetailAnchor(ANCHOR_MINE, (float)bx, (float)bz, ty);
        decoSet(bx + (int)roundf(px * side * 3.0f), ly + 1, bz + (int)roundf(pz * side * 3.0f), LANTERN);
        decoSet(bx + (int)roundf(px * side * 3.0f), ly + 2, bz + (int)roundf(pz * side * 3.0f), IRON);
        addLight(Vector3{ (bx + 0.5f) * CUBE_SIZE, (float)(ly + 1) * CUBE_SIZE, (bz + 0.5f) * CUBE_SIZE }, Color{ 255, 176, 82, 255 }, 5.4f, 1.15f, LIGHT_LANTERN, 2.2f, 0.0f);
        // Alone caldo che entra nella bocca della caverna, non solo fuori.
        addLight(Vector3{ (ex - dx * 5.0f + 0.5f) * CUBE_SIZE, (float)(ly + 2) * CUBE_SIZE, (ez - dz * 5.0f + 0.5f) * CUBE_SIZE },
                 Color{ 255, 154, 64, 255 }, 6.2f, 0.95f, LIGHT_WINDOW, 4.0f, 0.0f);
        decoStats.mines++;
        decoStats.lanterns++;
        return;
    }
}

// Lago v3: superficie PIATTA a quota unica, centro profondo (WATER_DEEP),
// anello schiuma (WATER_FOAM) sul bordo, spiaggia di sabbia, massi/muschio.
// La profondita' e' geometria vera: colonne d'acqua sotto la superficie.
static void placeWaterPool(int cx, int cz, int radius, uint32_t seed) {
    int baseY = heightMap[mapIdx(cx, cz)];
    if (baseY <= 0) return;
    int surfY = baseY + 1;
    for (int dz = -radius - 2; dz <= radius + 2; dz++) for (int dx = -radius - 2; dx <= radius + 2; dx++) {
        float d = hypotf((float)dx, (float)dz) + (hash3D(cx + dx, 0, cz + dz, seed + 7u) - 0.5f) * 2.2f;
        int tx = cx + dx, tz = cz + dz;
        if (tx < 1 || tx >= WORLD_X - 1 || tz < 1 || tz >= WORLD_Z - 1) continue;
        size_t idx = mapIdx(tx, tz);
        if (terrainTopBlock(tx, tz) != SLOPE || pathMask[idx] > 0.01f) continue;
        int ty = heightMap[idx];
        if (ty <= 0 || ty > surfY + 1 || ty < surfY - 4) continue;
        if (d <= (float)radius - 2.2f) {
            // interno: colonna profonda + superficie
            for (int y = ty + 1; y < surfY; y++) decoSet(tx, y, tz, WATER_DEEP);
            decoSet(tx, surfY, tz, WATER);
            occMark(tx, tz, true);
        } else if (d <= (float)radius) {
            // bordo: schiuma irregolare dove l'acqua tocca la riva
            for (int y = ty + 1; y < surfY; y++) decoSet(tx, y, tz, WATER_DEEP);
            bool foam = hash3D(tx, 3, tz, seed + 11u) < 0.34f;
            decoSet(tx, surfY, tz, foam ? WATER_FOAM : WATER);
            occMark(tx, tz, true);
        } else if (d <= (float)radius + 1.6f) {
            // spiaggia: sabbia a quota riva, qualche sasso/muschio
            if (ty <= surfY) {
                decoSet(tx, std::max(ty + 1, surfY), tz,
                        (hash3D(tx, 5, tz, seed + 13u) < 0.30f) ? MOSS : ((hash3D(tx, 6, tz, seed + 14u) < 0.35f) ? PATH_STONE : SAND));
                occMark(tx, tz, false);
            }
        }
    }
    for (int i = 0; i < 12; i++) {
        float a = 6.2831853f * (float)i / 12.0f;
        int rx = cx + (int)roundf(cosf(a) * (float)(radius + 2));
        int rz = cz + (int)roundf(sinf(a) * (float)(radius + 2));
        if (rx < 1 || rx >= WORLD_X - 1 || rz < 1 || rz >= WORLD_Z - 1) continue;
        if (terrainTopBlock(rx, rz) != SLOPE) continue;
        int ty = heightMap[mapIdx(rx, rz)];
        decoSet(rx, ty + 1, rz, ((i & 1) != 0) ? ROCK : MOSS);
        if ((i % 3) == 0) decoSet(rx, ty + 2, rz, ROCK);
    }
    staticEmitters.push_back(StaticEmitter{ Vector3{ (cx + 0.5f) * CUBE_SIZE, (float)(surfY + 1) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE }, PART_SPLASH, (float)radius * 0.6f });
    gLakeSpots.push_back(Vector2{ (float)cx, (float)cz });
    addDetailAnchor(ANCHOR_LAKE, (float)cx, (float)cz, baseY);
    decoStats.waterPools++;
}

// Cascata voxel sul bordo della terra: getto d'acqua 3x3 che cade nel void
static void placeWaterfallAt(int x, int z, int topY) {
    for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
        int tx = x + dx, tz = z + dz;
        if (tx < 0 || tx >= WORLD_X || tz < 0 || tz >= WORLD_Z) continue;
        if (shapeMask[mapIdx(tx, tz)] > 0.02f) {
            // colonna di terra: i due blocchi in cima diventano acqua corrente
            int ty = heightMap[mapIdx(tx, tz)];
            for (int y = std::max(6, ty - 1); y <= ty; y++) {
                if (inWorld(tx, y, tz) && gridData[gridIdx(tx, y, tz)] == WALL) gridData[gridIdx(tx, y, tz)] = WATER;
            }
            decoSet(tx, ty + 1, tz, WATER);
        } else {
            // getto nel void sotto il bordo
            for (int y = std::max(8, topY); y >= 8; y--) decoSet(tx, y, tz, WATER);
        }
    }
    staticEmitters.push_back(StaticEmitter{ Vector3{ (x + 0.5f) * CUBE_SIZE, (float)(topY + 1) * CUBE_SIZE, (z + 0.5f) * CUBE_SIZE }, PART_SPLASH, 1.0f });
    decoStats.waterfalls++;
}

// Dettagli nelle camere delle grotte montuose: pozza di lava emissiva,
// stalagmiti, cristalli, funghi luminosi, luci e particelle
static void placeCaveDetails(const MountainCave& cave, uint32_t seed) {
    int cx = std::clamp((int)cave.center.x, 0, WORLD_X - 1);
    int cz = std::clamp((int)cave.center.y, 0, WORLD_Z - 1);
    int mountainTopY = heightMap[mapIdx(cx, cz)];
    int chamberRadius = 18;
    int chamberY = (int)floorf(mountainTopY * 0.55f);
    chamberY = std::min(chamberY, mountainTopY - chamberRadius - 6);
    chamberY = std::max(chamberY, 10);
    if (mountainTopY - chamberY < 8) return;
    Rng rng = { seed ^ 0xca7e5u };
    // Cerca il pavimento della camera: primo solido con aria sopra, dal basso
    auto findCaveFloor = [&](int fx, int fz, int& outFloorTop, int& outAirY) -> bool {
        outFloorTop = -1; outAirY = -1;
        for (int y = std::max(2, chamberY - chamberRadius); y <= chamberY + chamberRadius && y < WORLD_Y - 1; y++) {
            if (!inWorld(fx, y, fz) || !inWorld(fx, y + 1, fz)) continue;
            uint8_t here = gridData[gridIdx(fx, y, fz)];
            if (here != AIR && gridData[gridIdx(fx, y + 1, fz)] == AIR) {
                outFloorTop = y; outAirY = y + 1; return true;
            }
        }
        return false;
    };
    // pozza di lava al centro (sostituisce il pavimento rosso)
    for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++) {
        if (dx * dx + dz * dz > 5) continue;
        int fx = cx + dx, fz = cz + dz, ft = 0, ay = 0;
        if (!findCaveFloor(fx, fz, ft, ay)) continue;
        if (gridData[gridIdx(fx, ft, fz)] == PLAIN) gridData[gridIdx(fx, ft, fz)] = LAVA;
    }
    Vector3 lavaPos = { (cx + 0.5f) * CUBE_SIZE, (float)(chamberY - 4) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE };
    addLight(lavaPos, Color{ 255, 116, 40, 255 }, 8.0f, 1.25f, LIGHT_LAVA, rng.range(0.0f, 6.28f), 0.0f);
    staticEmitters.push_back(StaticEmitter{ lavaPos, PART_EMBER, 1.6f });
    // stalagmiti e cristalli lungo il perimetro
    for (int i = 0; i < 10; i++) {
        float a = rng.range(0.0f, 6.2831853f), r = rng.range(8.0f, 15.0f);
        int fx = cx + (int)roundf(cosf(a) * r), fz = cz + (int)roundf(sinf(a) * r), ft = 0, ay = 0;
        if (!findCaveFloor(fx, fz, ft, ay) || gridData[gridIdx(fx, ay, fz)] != AIR) continue;
        int h = 2 + (int)(rng.f() * 5.0f);
        bool crystal = rng.f() < 0.45f, purple = rng.f() < 0.5f;
        uint8_t mat = crystal ? (purple ? CRYSTAL_PURPLE : CRYSTAL_CYAN) : (((i & 1) != 0) ? ROCK_DARK : ROCK);
        for (int k = 0; k < h; k++) decoSet(fx, ay + k, fz, mat);
        if (crystal) decoStats.crystals++; else decoStats.stalagmites++;
        if (crystal && i % 3 == 0) {
            Vector3 cp = { (fx + 0.5f) * CUBE_SIZE, (float)(ay + h) * CUBE_SIZE, (fz + 0.5f) * CUBE_SIZE };
            addLight(cp, purple ? Color{ 150, 90, 255, 255 } : Color{ 80, 230, 235, 255 }, 3.4f, 0.9f,
                     purple ? LIGHT_CRYSTAL_PURPLE : LIGHT_CRYSTAL_CYAN, rng.range(0.0f, 6.28f), 1.2f);
            staticEmitters.push_back(StaticEmitter{ cp, PART_SPARK, 0.8f });
        }
    }
    // funghi luminosi sul pavimento
    for (int i = 0; i < 6; i++) {
        float a = rng.range(0.0f, 6.2831853f), r = rng.range(5.0f, 13.0f);
        int fx = cx + (int)roundf(cosf(a) * r), fz = cz + (int)roundf(sinf(a) * r), ft = 0, ay = 0;
        if (!findCaveFloor(fx, fz, ft, ay) || gridData[gridIdx(fx, ay, fz)] != AIR) continue;
        int stem = 2 + (int)(rng.f() * 2.0f);
        for (int k = 0; k <= stem; k++) decoSet(fx, ay + k, fz, MUSHROOM_GLOW);
        for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
            if (abs(dx) + abs(dz) > 1) continue; // cappello a croce voxel
            decoSet(fx + dx, ay + stem, fz + dz, MUSHROOM_GLOW);
        }
        decoStats.mushrooms++;
    }
}

// ----------------------------------------------------------------------------
// FASE C: ricerca siti, lanterne sul percorso, biomi e piazzamento
// ----------------------------------------------------------------------------

// Cerca un sito adatto per una struttura: terra piena, piatta entro maxSlope,
// bioma richiesto (se diverso da MEADOW), lontano da un punto da evitare.
// nearMin < 0 = punto casuale in tutta la mappa; altrimenti anello attorno a near.
static bool findStructureSite(Rng& rng, int radius, int maxSlope, BiomeId wantBiome,
                              Vector2 near, float nearMin, float nearMax,
                              Vector2 avoid, float avoidDist,
                              int& outX, int& outZ, int& outBaseY) {
    for (int attempt = 0; attempt < 800; attempt++) {
        int cx, cz;
        if (nearMin >= 0.0f) {
            float a = rng.range(0.0f, 6.2831853f), d = rng.range(nearMin, nearMax);
            cx = (int)(near.x + cosf(a) * d); cz = (int)(near.y + sinf(a) * d);
        } else {
            cx = (int)rng.range(90.0f, (float)WORLD_X - 90.0f);
            cz = (int)rng.range(90.0f, (float)WORLD_Z - 90.0f);
        }
        int minT, maxT;
        if (!greenSiteCheck(cx, cz, radius, maxSlope, minT, maxT)) continue;
        if (wantBiome != BIOME_MEADOW && biomeMap[mapIdx(cx, cz)] != (uint8_t)wantBiome) continue;
        if (avoidDist > 0.0f && hypotf((float)cx - avoid.x, (float)cz - avoid.y) < avoidDist) continue;
        outX = cx; outZ = cz; outBaseY = maxT;
        return true;
    }
    return false;
}

// Lanterne lungo il percorso principale: un palo in legno con braccio verso
// il sentiero, lanterna emissiva e luce calda con flicker
static void placeRouteLanterns(uint32_t seed, Vector2 start) {
    if (mainRouteGlobal.size() < 2) return;
    Rng rng = { seed ^ 0x1a17e5u };
    float nextDist = LANTERN_SPACING * 0.5f, traveled = 0.0f;
    for (size_t i = 0; i + 1 < mainRouteGlobal.size(); i++) {
        Vector2 a = mainRouteGlobal[i], b = mainRouteGlobal[i + 1];
        float len = hypotf(b.x - a.x, b.y - a.y);
        if (len < 1e-3f) continue;
        while (nextDist <= traveled + len) {
            float t = (nextDist - traveled) / len;
            float qx = a.x + (b.x - a.x) * t, qz = a.y + (b.y - a.y) * t;
            float tx = (b.x - a.x) / len, tz = (b.y - a.y) / len;
            float perpX = -tz, perpZ = tx;
            for (int attempt = 0; attempt < 8; attempt++) {
                float side = (attempt & 1) ? 1.0f : -1.0f;
                float off = (attempt < 2) ? rng.range(27.0f, 36.0f) : (30.0f + (float)(attempt - 2) * 3.0f);
                int lx = (int)(qx + perpX * side * off), lz = (int)(qz + perpZ * side * off);
                if (lx < 2 || lx >= WORLD_X - 2 || lz < 2 || lz >= WORLD_Z - 2) continue;
                size_t idx = mapIdx(lx, lz);
                if (shapeMask[idx] < 0.86f || decoOccupancy[idx] != 0 || pathMask[idx] > 0.01f) continue;
                if (terrainTopBlock(lx, lz) != SLOPE) continue;
                if (hypotf((float)lx - start.x, (float)lz - start.y) < 14.0f) continue;
                int ty = heightMap[idx];
                // base in pietra e palo in legno scuro
                decoSet(lx, ty + 1, lz, ROCK);
                for (int y = 2; y <= 9; y++) decoSet(lx, ty + y, lz, WOOD_DARK);
                // braccio verso il sentiero
                int ax = lx, az = lz;
                for (int s = 1; s <= 2; s++) {
                    ax = lx - (int)roundf(perpX * side * (float)s);
                    az = lz - (int)roundf(perpZ * side * (float)s);
                    decoSet(ax, ty + 9, az, WOOD);
                }
                // lanterna appesa sotto la punta del braccio
                decoSet(ax, ty + 9, az, METAL_DARK);
                decoSet(ax, ty + 8, az, LANTERN);
                decoSet(ax, ty + 7, az, LANTERN);
                occMark(lx, lz, true);
                Vector3 lp = { (ax + 0.5f) * CUBE_SIZE, (float)(ty + 7) * CUBE_SIZE, (az + 0.5f) * CUBE_SIZE };
                addLight(lp, Color{ 255, 196, 108, 255 }, 3.4f, 0.95f, LIGHT_LANTERN, rng.range(0.0f, 6.28f), 9.0f);
                decoStats.lanterns++;
                break;
            }
            nextDist += LANTERN_SPACING;
        }
        traveled += len;
    }
}

// Cerca 2 punti sul bordo della terra (verde, alto, lontano dal rosso) per le cascate
static void placeWaterfalls(uint32_t seed) {
    Rng rng = { seed ^ 0x3a7e5u };
    int placed = 0;
    for (int attempt = 0; attempt < 20000 && placed < 2; attempt++) {
        int x = (int)rng.range(40.0f, (float)WORLD_X - 40.0f);
        int z = (int)rng.range(40.0f, (float)WORLD_Z - 40.0f);
        size_t idx = mapIdx(x, z);
        float sm = shapeMask[idx];
        if (sm < 0.02f || sm > 0.40f) continue; // fascia di bordo della terra
        uint8_t top = terrainTopBlock(x, z);
        if (top != SLOPE && top != PEAK) continue;
        int ty = heightMap[idx];
        if (ty < WORLD_Y_OFFSET + 20) continue;
        if (pathDistance[idx] < 35.0f) continue;
        bool edge = false;
        for (int d = 1; d <= 6 && !edge; d++) {
            if (x - d >= 0 && shapeMask[mapIdx(x - d, z)] <= 0.02f) edge = true;
            if (x + d < WORLD_X && shapeMask[mapIdx(x + d, z)] <= 0.02f) edge = true;
            if (z - d >= 0 && shapeMask[mapIdx(x, z - d)] <= 0.02f) edge = true;
            if (z + d < WORLD_Z && shapeMask[mapIdx(x, z + d)] <= 0.02f) edge = true;
        }
        if (!edge) continue;
        placeWaterfallAt(x, z, ty);
        placed++;
    }
}

// Genera la mappa dei biomi: meadow vicino allo spawn, foresta dove il rumore
// regionale e' positivo, crystal vicino a montagne/grotte/altezze, portal
// nell'alone attorno al sito del portale. Transizioni morbide col rumore.
static void generateBiomes(uint32_t seed, Vector2 start) {
    biomeMap.assign((size_t)WORLD_X * WORLD_Z, (uint8_t)BIOME_MEADOW);
    gSpawnNode = start;
    gPortalSiteOk = false;
    // 1) sito del portale: terra piena e piatta lontano dallo spawn
    Rng rng = { seed ? (seed ^ 0x70a7a1u) : 41u };
    for (int attempt = 0; attempt < 4000 && !gPortalSiteOk; attempt++) {
        float a = rng.range(0.0f, 6.2831853f), d = rng.range(260.0f, 460.0f);
        int px = (int)(start.x + cosf(a) * d), pz = (int)(start.y + sinf(a) * d * 0.62f);
        int minT, maxT;
        if (!greenSiteCheck(px, pz, 17, 22, minT, maxT)) continue;
        gPortalSite = { (float)px, (float)pz };
        gPortalSiteOk = true;
    }
    // 2) bioma per ogni colonna di terra
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] <= 0.02f) continue;
            float n1 = fbmPerlin(x * 0.0042f, z * 0.0042f, seed + 5501u, 3);
            float n2 = fbmPerlin(x * 0.0090f, z * 0.0090f, seed + 5507u, 3);
            float fh = floatHeightMap[idx];
            float mountProx = smoothStep(24.0f, 34.0f, fh); // vicino alla soglia gialla
            float nearCave = 0.0f;
            for (const MountainCave& cave : mountainCaves) {
                float dc = hypotf((float)x - cave.entrance.x, (float)z - cave.entrance.y);
                nearCave = std::max(nearCave, 1.0f - smoothStep(40.0f, 90.0f, dc));
            }
            float dSpawn = hypotf((float)x - start.x, (float)z - start.y);
            float dPortal = gPortalSiteOk ? hypotf((float)x - gPortalSite.x, (float)z - gPortalSite.y) : 1e9f;
            float forestW = smoothStep(0.02f, 0.30f, n1) + smoothStep(0.10f, 0.45f, n2) * 0.5f
                          - (1.0f - smoothStep(60.0f, 180.0f, dSpawn)) * 0.6f;
            float crystalW = mountProx * 1.1f + nearCave * 0.9f + smoothStep(0.25f, 0.55f, n2) * 0.5f * smoothStep(14.0f, 26.0f, fh);
            uint8_t b = (uint8_t)BIOME_MEADOW;
            if (forestW > 0.55f) b = (uint8_t)BIOME_FOREST;
            if (crystalW > 0.75f) b = (uint8_t)BIOME_CRYSTAL;
            if (dPortal < 140.0f) b = (uint8_t)BIOME_PORTAL; // alone del landmark
            if (dSpawn < 120.0f && mountProx < 0.5f && nearCave < 0.4f) b = (uint8_t)BIOME_MEADOW;
            biomeMap[idx] = b;
        }
    }
}

// Piazzamento sparso di alberi, cespugli, erba, fiori, rocce, cristalli e
// rampicanti: griglia jitterata deterministica con controlli di bioma,
// pendenza, distanza dal percorso, occupazione e budget voxel.
static void scatterNature(uint32_t seed, Vector2 start, Rng& rng) {
    // --- ALBERI ---
    for (int gz = 30; gz < WORLD_Z - 30; gz += 30) {
        for (int gx = 30; gx < WORLD_X - 30; gx += 30) {
            int x = gx + (int)rng.range(-10.0f, 10.0f), z = gz + (int)rng.range(-10.0f, 10.0f);
            if (x < 30 || x >= WORLD_X - 30 || z < 30 || z >= WORLD_Z - 30) continue;
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.86f || pathMask[idx] > 0.015f || pathDistance[idx] < 33.0f) continue;
            if (decoOccupancy[idx] != 0 || terrainTopBlock(x, z) != SLOPE) continue;
            if (hypotf((float)x - start.x, (float)z - start.y) < 26.0f) continue;
            if (hypotf((float)x - gPortalSite.x, (float)z - gPortalSite.y) < 24.0f) continue;
            uint8_t b = biomeMap[idx];
            float chance = (b == BIOME_MEADOW) ? 0.30f : ((b == BIOME_FOREST) ? 0.78f : ((b == BIOME_PORTAL) ? 0.20f : 0.06f));
            if (rng.f() > chance * TREE_DENSITY * DECORATION_DENSITY) continue;
            // pendenza locale bassa: controllo 4 punti a distanza 7
            int ty = heightMap[idx];
            static const int probe[4][2] = { { 7, 0 }, { -7, 0 }, { 0, 7 }, { 0, -7 } };
            bool slopeOk = true;
            for (int q = 0; q < 4 && slopeOk; q++) {
                int nx = x + probe[q][0], nz = z + probe[q][1];
                if (nx < 1 || nx >= WORLD_X - 1 || nz < 1 || nz >= WORLD_Z - 1) { slopeOk = false; break; }
                if (shapeMask[mapIdx(nx, nz)] < 0.5f) slopeOk = false;
                else if (abs(heightMap[mapIdx(nx, nz)] - ty) > 9) slopeOk = false;
            }
            if (!slopeOk) continue;
            if (decoStats.voxels > MAX_STATIC_DECORATION_VOXELS - 4000) continue; // lascia margine
            int kind; // 0 quercia, 1 pino, 2 albero rosa
            if (b == BIOME_FOREST) kind = (rng.f() < 0.62f) ? 1 : 0;
            else if (b == BIOME_CRYSTAL) kind = 1;
            else kind = (rng.f() < 0.06f) ? 2 : 0;
            if (kind == 1) {
                placePineTree(x, z, ty, 15 + (int)rng.range(0.0f, 8.0f), seed);
            } else if (kind == 2) {
                placeOakTree(x, z, ty, 12 + (int)rng.range(0.0f, 5.0f), true, false, seed);
            } else {
                bool big = rng.f() < 0.08f;
                int h = big ? (22 + (int)rng.range(0.0f, 7.0f)) : (13 + (int)rng.range(0.0f, 6.0f));
                placeOakTree(x, z, ty, h, false, big, seed);
            }
        }
    }
    // --- CESPUGLI ---
    for (int gz = 20; gz < WORLD_Z - 20; gz += 15) {
        for (int gx = 20; gx < WORLD_X - 20; gx += 15) {
            int x = gx + (int)rng.range(-5.0f, 5.0f), z = gz + (int)rng.range(-5.0f, 5.0f);
            if (x < 20 || x >= WORLD_X - 20 || z < 20 || z >= WORLD_Z - 20) continue;
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.86f || pathMask[idx] > 0.015f || pathDistance[idx] < 27.0f) continue;
            if (decoOccupancy[idx] != 0 || terrainTopBlock(x, z) != SLOPE) continue;
            if (heightMap[idx] >= WORLD_Y_OFFSET + YELLOW_START_VOXELS - 6) continue;
            uint8_t b = biomeMap[idx];
            float chance = (b == BIOME_MEADOW) ? 0.34f : ((b == BIOME_FOREST) ? 0.55f : ((b == BIOME_PORTAL) ? 0.30f : 0.10f));
            if (rng.f() > chance * DECORATION_DENSITY) continue;
            int ty = heightMap[idx];
            bool flat = true;
            static const int probe[4][2] = { { 3, 0 }, { -3, 0 }, { 0, 3 }, { 0, -3 } };
            for (int q = 0; q < 4 && flat; q++) {
                int nx = x + probe[q][0], nz = z + probe[q][1];
                if (nx < 1 || nx >= WORLD_X - 1 || nz < 1 || nz >= WORLD_Z - 1 || terrainTopBlock(nx, nz) != SLOPE) flat = false;
                else if (abs(heightMap[mapIdx(nx, nz)] - ty) > 4) flat = false;
            }
            if (!flat) continue;
            placeBush(x, z, ty, seed, rng.f() < 0.45f);
        }
    }
    // --- ERBA ALTA E FIORI ---
    for (int gz = 4; gz < WORLD_Z - 4; gz += 5) {
        for (int gx = 4; gx < WORLD_X - 4; gx += 5) {
            int x = gx + (int)(hash3D(gx, 0, gz, seed + 3001u) * 5.0f);
            int z = gz + (int)(hash3D(gx, 1, gz, seed + 3003u) * 5.0f);
            if (x < 4 || x >= WORLD_X - 4 || z < 4 || z >= WORLD_Z - 4) continue;
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.84f || pathMask[idx] > 0.015f || decoOccupancy[idx] != 0) continue;
            if (terrainTopBlock(x, z) != SLOPE) continue;
            uint8_t b = biomeMap[idx];
            float gChance = GRASS_DENSITY * DECORATION_DENSITY, fChance = FLOWER_DENSITY * DECORATION_DENSITY;
            if (b == BIOME_CRYSTAL) { gChance *= 0.35f; fChance *= 0.2f; }
            if (b == BIOME_PORTAL) { gChance *= 0.5f; fChance *= 1.2f; }
            float roll = rng.f();
            if (roll < gChance * 0.55f) placeGrassTuft(x, z, seed, roll < gChance * 0.2f);
            else if (roll > 1.0f - fChance) placeFlower(x, z, seed);
        }
    }
    // --- ROCCE E CRISTALLI ---
    for (int gz = 24; gz < WORLD_Z - 24; gz += 24) {
        for (int gx = 24; gx < WORLD_X - 24; gx += 24) {
            int x = gx + (int)rng.range(-9.0f, 9.0f), z = gz + (int)rng.range(-9.0f, 9.0f);
            if (x < 24 || x >= WORLD_X - 24 || z < 24 || z >= WORLD_Z - 24) continue;
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.86f || pathMask[idx] > 0.015f || pathDistance[idx] < 31.0f) continue;
            if (decoOccupancy[idx] != 0 || terrainTopBlock(x, z) != SLOPE) continue;
            uint8_t b = biomeMap[idx];
            int ty = heightMap[idx];
            float roll = rng.f();
            // rocce
            float rChance = ((b == BIOME_FOREST) ? 0.35f : ((b == BIOME_CRYSTAL) ? 0.40f : ((b == BIOME_PORTAL) ? 0.25f : 0.18f))) * ROCK_DENSITY * DECORATION_DENSITY;
            if (roll < rChance) {
                if (rng.f() < 0.55f) placeBoulder(x, z, ty, seed, rng.range(0.7f, 1.15f));
                else placeRockCluster(x, z, seed);
                continue;
            }
            // cristalli
            float cChance = ((b == BIOME_CRYSTAL) ? 0.55f : ((b == BIOME_PORTAL) ? 0.20f : ((b == BIOME_FOREST) ? 0.10f : 0.04f))) * CRYSTAL_DENSITY * DECORATION_DENSITY;
            if (roll > 1.0f - cChance) {
                bool purple = rng.f() < 0.45f || b == BIOME_PORTAL;
                placeCrystalCluster(x, z, seed, purple, rng.range(0.75f, 1.2f), rng.f() < 0.45f);
            }
        }
    }
    // --- RAMPICANTI SU SCOGLIERE VICINO AL VERDE (foresta e portale) ---
    for (int z = 6; z < WORLD_Z - 6; z += 4) {
        for (int x = 6; x < WORLD_X - 6; x += 4) {
            size_t idx = mapIdx(x, z);
            uint8_t b = biomeMap[idx];
            if (b != BIOME_FOREST && b != BIOME_PORTAL) continue;
            if (terrainTopBlock(x, z) != SLOPE) continue;
            if (hash3D(x, 0, z, seed + 6101u) > 0.16f) continue;
            int ty = heightMap[idx];
            static const int dirs[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
            for (int d = 0; d < 4; d++) {
                int nx = x + dirs[d][0], nz = z + dirs[d][1];
                if (terrainTopBlock(nx, nz) != PEAK) continue;
                int rockTop = heightMap[mapIdx(nx, nz)];
                if (rockTop - ty < 4) continue;
                int len = std::min(4, rockTop - ty - 1);
                placeVineStrand(x, rockTop - 1, z, len);
                break;
            }
        }
    }
}


// ----------------------------------------------------------------------------
// Scatter leggero v2: 24 varianti instanziate per chunk, vento in shader.
// Altezze in celle: erba 1,6-3,2 (0,35-0,68 player), fiori ~2,6,
// cespugli ~3,6, sassi 0,7-1,6. Base ferma, piegamento quadratico.
// ----------------------------------------------------------------------------
struct ScatterInstance { Vector3 base; uint8_t variant; float scale; float phase; };
static std::vector<ScatterInstance> gScatter;
static int gScatterDrawnInstances = 0;
static int gScatterDrawnVertices = 0;
static void generateScatter(uint32_t seed) {
    gScatter.clear(); gScatter.reserve(90000);
    for (int gz = 6; gz < WORLD_Z - 6; gz += 4) {
        for (int gx = 6; gx < WORLD_X - 6; gx += 4) {
            float h1 = hash3D(gx, 11, gz, seed + 7101u);
            float h2 = hash3D(gx, 13, gz, seed + 7103u);
            int x = gx + (int)(h1 * 4.0f), z = gz + (int)(h2 * 4.0f);
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.84f || decoOccupancy[idx] != 0) continue;
            uint8_t top = terrainTopBlock(x, z);
            uint8_t biome = biomeMap[idx];
            float chance = 0.0f; uint8_t variant = 0;
            float roll = hash3D(x, 17, z, seed + 7107u);
            float pick = hash3D(x, 19, z, seed + 7109u);
            if (top == SLOPE && pathMask[idx] < 0.015f) {
                chance = (biome == BIOME_FOREST) ? 0.62f : ((biome == BIOME_CRYSTAL) ? 0.28f : 0.50f);
                if (pick < 0.34f) variant = (pick < 0.18f) ? 0 : 1;                    // erba
                else if (pick < 0.385f) variant = (uint8_t)(5 + (int)(roll * 5.0f) % 5); // fiori, pochi
                else if (pick < 0.50f) variant = (pick < 0.46f) ? 10 : 11;             // cespugli
                else if (pick < 0.58f) variant = (uint8_t)(12 + (int)(roll * 3.0f) % 3); // sassi
                else if (pick < 0.66f) variant = (biome == BIOME_FOREST) ? 4 : 3;      // felce/trifoglio
                else if (pick < 0.72f) variant = (biome == BIOME_CRYSTAL) ? 16 : 15;   // funghi
                else if (pick < 0.80f) variant = (uint8_t)(17 + (int)(roll * 3.0f) % 3); // foglie/rametto/muschio
                else if (pick < 0.86f) variant = (biome == BIOME_MEADOW) ? 21 : 2;     // spighe/secco
                else if (pick < 0.93f) variant = 23;                                   // erba fiorita
                else variant = 22;                                                     // piantina
                // canne solo vicino ad acqua decorativa
                bool nearWater = false;
                for (int dz=-6;dz<=6&&!nearWater;dz+=3) for(int dx=-6;dx<=6;dx+=3){
                    int nx=x+dx,nz=z+dz; if(nx<1||nx>=WORLD_X-1||nz<1||nz>=WORLD_Z-1) continue;
                    int nh=heightMap[mapIdx(nx,nz)];
                    if(nh>0 && gridData[gridIdx(nx,nh+1,nz)]==WATER) nearWater=true;
                }
                if (nearWater && pick > 0.55f) variant = 20;
            } else if (top == PLAIN && pathDistance[idx] > 25.0f && pathDistance[idx] < 48.0f) {
                chance = 0.20f;
                variant = (pick < 0.45f) ? 2 : ((pick < 0.75f) ? 12 : 18);
            } else continue;
            // Cluster v3: scatter fittissimo in vegetazione, muschio/sassi nelle rovine
            float clusterBoost = 0.0f;
            for (const ClusterSpot& c : gVegClusters) {
                float d = hypotf((float)x - c.x, (float)z - c.z);
                if (d < c.r) clusterBoost = std::max(clusterBoost, 1.0f - d / c.r);
            }
            float ruinBoost = 0.0f;
            for (const ClusterSpot& c : gRuinClusters) {
                float d = hypotf((float)x - c.x, (float)z - c.z);
                if (d < c.r) ruinBoost = std::max(ruinBoost, 1.0f - d / c.r);
            }
            if (top == SLOPE && clusterBoost > 0.05f && true) {
                chance = std::max(chance, 0.55f + clusterBoost * 0.45f);
                if (pick < 0.55f) variant = 1;        // erba alta
                else if (pick < 0.72f) variant = 4;   // felce
                else if (pick < 0.86f) variant = 10;  // cespuglio
                else if (pick < 0.94f) variant = 23;  // erba fiorita
            } else if (top == SLOPE && ruinBoost > 0.05f) {
                chance = std::max(chance, 0.45f + ruinBoost * 0.45f);
                if (pick < 0.34f) variant = 19;       // muschio
                else if (pick < 0.58f) variant = 12;  // sasso
                else if (pick < 0.74f) variant = 4;   // felce
                else if (pick < 0.86f) variant = 18;  // rametto
            }
            if (roll > chance) continue;
            int ty = heightMap[idx];
            if (ty <= 0 || ty >= WORLD_Y_OFFSET + YELLOW_START_VOXELS - 4) continue;
            ScatterInstance inst;
            inst.base = { (x + 0.5f) * CUBE_SIZE, (float)(ty + 1) * CUBE_SIZE, (z + 0.5f) * CUBE_SIZE };
            inst.variant = variant;
            inst.scale = 1.08f + hash3D(x, 23, z, seed + 7111u) * 0.42f
                       + clusterBoost * 0.35f; // vegetazione alta nei cluster
            inst.phase = hash3D(x, 29, z, seed + 7113u) * 6.2831853f;
            gScatter.push_back(inst);
            if ((int)gScatter.size() >= 90000) return;
        }
    }
}


// ----------------------------------------------------------------------------
// Prop piccoli di dettaglio a micro-voxel 1/8 (approvati da Leonardo).
// Verdure, fiori, scatter naturale e oggetti contestuali villaggio/rovine/
// portale. Le istanze sono piazzate qui; geometria template 1/8 + LOD 1/4,
// greedy meshing e mesh per chunk sono nella sezione scatter più sotto.
// Non bloccano BFS/percorso: niente decoBlocked, supporto sempre verificato.
// ----------------------------------------------------------------------------
enum SmallPropVariant : uint8_t {
    SP_CARROT=0, SP_PUMPKIN=1, SP_WHEAT=2, SP_CABBAGE=3,
    SP_FLOWER_RED=4, SP_FLOWER_YELLOW=5, SP_FLOWER_PURPLE=6, SP_FLOWER_PINK=7,
    SP_GRASS=8, SP_GRASS_TALL=9, SP_FERN=10, SP_BUSH=11,
    SP_MUSHROOM=12, SP_MUSHROOM_GLOW=13, SP_STONES=14, SP_MOSS_STONE=15,
    SP_LEAVES=16, SP_TWIG=17, SP_MOSS=18, SP_LANTERN=19, SP_TORCH=20,
    SP_CANDLE=21, SP_BOTTLE=22, SP_JAR=23, SP_BOOKS=24, SP_TOOL=25,
    SP_PRODUCE_CRATE=26, SP_SACK=27, SP_CRATE=28, SP_BARREL=29,
    SP_CRYSTAL_CYAN=30, SP_CRYSTAL_PURPLE=31, SP_FLOWER_POT=32,
    SP_BUCKET=33, SP_ROPE=34, SP_BREAD=35, SP_POTION=36, SP_REEDS=37,
    SP_DRY_GRASS=38, SP_CLOVER=39, SP_SEEDLING=40, SP_BERRY_BUSH=41,
    SP_VARIANT_COUNT=42
};
struct SmallPropInstance {
    Vector3 base;       // superficie di appoggio, coordinate mondo
    uint8_t variant;
    float scale;
    float phase;
    uint8_t rot;        // rotazioni a quarti di giro: niente angoli arbitrari
};
static std::vector<SmallPropInstance> gSmallProps;
static std::vector<uint8_t> gSmallPropOccupancy;
static int gSmallPropCounts[SP_VARIANT_COUNT] = {};
static int gSmallPropDrawnNearInstances = 0;
static int gSmallPropDrawnFarInstances = 0;
static long gSmallPropDrawnNearVertices = 0;
static long gSmallPropDrawnFarVertices = 0;
static long gSmallPropDrawnNearQuads = 0;
static long gSmallPropDrawnFarQuads = 0;

static float smallPropFootprint(uint8_t v) {
    switch (v) {
        case SP_PUMPKIN: case SP_BUSH: case SP_BERRY_BUSH: case SP_PRODUCE_CRATE:
        case SP_SACK: case SP_CRATE: case SP_BARREL: return 1.45f;
        case SP_GRASS: case SP_GRASS_TALL: case SP_FERN: case SP_STONES:
        case SP_MOSS_STONE: case SP_LEAVES: case SP_TWIG: case SP_MOSS:
        case SP_REEDS: case SP_DRY_GRASS: return 1.25f;
        default: return 0.85f;
    }
}

// Controlla appoggio e aria libera sopra una superficie già nota (banco,
// davanzale, piattaforma, rim pozzo, piano forno). surfaceY è in celle:
// il voxel solido di appoggio sta a surfaceY-1.
static bool smallPropSurfaceFree(int x, int z, int surfaceY, uint8_t variant) {
    if (x < 2 || x >= WORLD_X - 2 || z < 2 || z >= WORLD_Z - 2) return false;
    if (surfaceY < 2 || surfaceY >= WORLD_Y - 5) return false;
    if (gSmallPropOccupancy[mapIdx(x, z)]) return false;
    // Superfici elevate strette (banco/piano/piattaforma): basta il centro.
    int r = (surfaceY > heightMap[mapIdx(x, z)] + 1) ? 0 : ((smallPropFootprint(variant) > 1.2f) ? 1 : 0);
    for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++) {
        int tx = x + dx, tz = z + dz;
        if (gridData[gridIdx(tx, surfaceY - 1, tz)] == AIR) return false;
        uint8_t below = gridData[gridIdx(tx, surfaceY - 1, tz)];
        if (below == WATER || below == WATER_DEEP || below == LAVA || below == PORTAL) return false;
        for (int y = surfaceY; y <= surfaceY + 2; y++) {
            uint8_t id = gridData[gridIdx(tx, y, tz)];
            if (id != AIR) return false;
        }
    }
    return true;
}

static bool addSmallPropSurface(uint8_t variant, int x, int z, int surfaceY,
                                uint32_t seed, float scale = 1.0f) {
    if ((int)gSmallProps.size() >= MAX_SMALL_PROP_INSTANCES) return false;
    if (!smallPropSurfaceFree(x, z, surfaceY, variant)) return false;
    SmallPropInstance inst;
    inst.base = { (x + 0.5f) * CUBE_SIZE, (float)surfaceY * CUBE_SIZE, (z + 0.5f) * CUBE_SIZE };
    inst.variant = variant;
    inst.scale = scale * (0.92f + hash3D(x, surfaceY, z, seed + 9101u) * 0.16f);
    inst.phase = hash3D(x, 31, z, seed + 9103u) * 6.2831853f;
    inst.rot = (uint8_t)((int)(hash3D(x, 37, z, seed + 9107u) * 4.0f) & 3);
    gSmallProps.push_back(inst);
    gSmallPropOccupancy[mapIdx(x, z)] = 1;
    gSmallPropCounts[variant]++;
    decoStats.smallProps18++;
    return true;
}

// Piazzamento a terra: solo verde/percorso secondario solido, pendenza
// locale contenuta, fuori dal rosso e da acqua/void. allowFarm appoggia
// sopra FARM_SOIL già piazzato nell'orto.
static bool addSmallPropGround(uint8_t variant, int x, int z, uint32_t seed,
                               float scale = 1.0f, bool allowFarm = false,
                               bool allowPathEdge = false) {
    if ((int)gSmallProps.size() >= MAX_SMALL_PROP_INSTANCES) return false;
    if (x < 3 || x >= WORLD_X - 3 || z < 3 || z >= WORLD_Z - 3) return false;
    size_t idx = mapIdx(x, z);
    if (shapeMask[idx] < 0.84f || gSmallPropOccupancy[idx]) return false;
    if (pathMask[idx] > 0.015f) return false;
    if (!allowPathEdge && pathDistance[idx] < 23.0f) return false;
    if (allowPathEdge && pathDistance[idx] < 21.0f) return false;
    uint8_t top = terrainTopBlock(x, z);
    if (top != SLOPE && !(allowPathEdge && top == PLAIN)) return false;
    int ty = heightMap[idx];
    if (ty <= 0 || ty >= WORLD_Y_OFFSET + YELLOW_START_VOXELS - 4) return false;
    int surfaceY = ty + 1;
    if (allowFarm && gridData[gridIdx(x, ty + 1, z)] == FARM_SOIL) surfaceY = ty + 2;
    int r = (smallPropFootprint(variant) > 1.2f) ? 1 : 0;
    for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++) {
        int tx = x + dx, tz = z + dz;
        size_t ti = mapIdx(tx, tz);
        if (shapeMask[ti] < 0.80f || pathMask[ti] > 0.02f) return false;
        int th = heightMap[ti];
        if (th <= 0 || abs(th - ty) > 2) return false;
        uint8_t ttop = terrainTopBlock(tx, tz);
        if (ttop != SLOPE && !(allowPathEdge && ttop == PLAIN)) return false;
        // Sopra la superficie deve esserci aria: niente intersezioni con
        // muri, tronchi, rocce o altre decorazioni solide.
        for (int y = surfaceY; y <= surfaceY + 2; y++) {
            uint8_t id = gridData[gridIdx(tx, y, tz)];
            // Nell'orto le file CROP/GRASS_DARK sono già lì: il prop 1/8
            // sta tra le coltivazioni, non deve essere scartato per loro.
            if (allowFarm && (id == CROP || id == GRASS_DARK || id == FARM_SOIL)) continue;
            if (id != AIR) return false;
        }
    }
    return addSmallPropSurface(variant, x, z, surfaceY, seed, scale);
}

static int addSmallPropsNear(const DetailAnchor& a, const uint8_t* variants, int variantCount,
                             int wanted, float radiusMin, float radiusMax,
                             uint32_t seed, float scale = 1.0f) {
    Rng rng = { seed ^ ((uint32_t)(a.x * 73856093.0f) ^ (uint32_t)(a.z * 19349663.0f) ^ (uint32_t)a.kind * 2654435761u) };
    int placed = 0;
    for (int attempt = 0; attempt < wanted * 18 && placed < wanted; attempt++) {
        float ang = rng.range(0.0f, 6.2831853f);
        float dist = rng.range(radiusMin, radiusMax);
        int x = (int)roundf(a.x + cosf(ang) * dist);
        int z = (int)roundf(a.z + sinf(ang) * dist);
        uint8_t v = variants[(int)(rng.f() * (float)variantCount) % variantCount];
        if (addSmallPropGround(v, x, z, seed + (uint32_t)attempt * 17u, scale)) placed++;
    }
    return placed;
}

static void generateSmallProps(uint32_t seed) {
    gSmallProps.clear();
    gSmallProps.reserve(MAX_SMALL_PROP_INSTANCES);
    gSmallPropOccupancy.assign((size_t)WORLD_X * WORLD_Z, 0);
    for (int i = 0; i < SP_VARIANT_COUNT; i++) gSmallPropCounts[i] = 0;
    decoStats.smallProps18 = 0;
    // Lo scatter esistente diventa anch'esso 1/8: marca le sue celle per
    // non sovrapporre i dettagli contestuali esattamente sopra.
    for (const ScatterInstance& s : gScatter) {
        int x = (int)floorf(s.base.x / CUBE_SIZE), z = (int)floorf(s.base.z / CUBE_SIZE);
        if (x >= 0 && x < WORLD_X && z >= 0 && z < WORLD_Z)
            gSmallPropOccupancy[mapIdx(x, z)] = 1;
    }

    // --- Dettagli contestuali per landmark ---
    for (const DetailAnchor& a : gDetailAnchors) {
        int ax = (int)roundf(a.x), az = (int)roundf(a.z);
        switch (a.kind) {
            case ANCHOR_HUT: {
                static const uint8_t v[] = {SP_FLOWER_POT,SP_BUCKET,SP_TOOL,SP_SACK,SP_CRATE,SP_BARREL,SP_FLOWER_RED,SP_FLOWER_PINK,SP_FLOWER_POT,SP_SACK,SP_CRATE,SP_LANTERN,SP_CANDLE,SP_BOOKS};
                addSmallPropsNear(a, v, 14, 12, 8.0f, 15.0f, seed + 1001u);
                break;
            }
            case ANCHOR_STALL: {
                // Merci 1/8 sul banco vero (superficie baseY+4), non a terra.
                static const uint8_t counter[] = {SP_PRODUCE_CRATE,SP_BOTTLE,SP_JAR,SP_BREAD,SP_BOOKS,SP_POTION,SP_CANDLE};
                // Ancora = centro bancarella (x0+4,z0+2): il banco vero sta
                // a x ax-4..ax+4, z az-2..az-1. Slot liberi garantiti per
                // due cassette merci sulla fila davanti (dx pari, z0).
                addSmallPropSurface(SP_PRODUCE_CRATE, ax - 2, az - 2, a.baseY + 4, seed + 1105u, 0.82f);
                addSmallPropSurface(SP_PRODUCE_CRATE, ax + 2, az - 2, a.baseY + 4, seed + 1107u, 0.82f);
                for (int i = 0; i < 14; i++) {
                    int x = ax - 4 + (int)(hash3D(ax, i, az, seed + 1101u) * 9.0f);
                    int z = az - 2 + (int)(hash3D(ax, i, az, seed + 1103u) * 2.0f);
                    addSmallPropSurface(counter[i % 7], x, z, a.baseY + 4, seed + 1111u + (uint32_t)i * 13u, 0.82f);
                }
                static const uint8_t v[] = {SP_PRODUCE_CRATE,SP_PUMPKIN,SP_SACK,SP_CRATE,SP_BARREL,SP_JAR,SP_BOTTLE,SP_FLOWER_YELLOW};
                addSmallPropsNear(a, v, 8, 10, 7.0f, 13.0f, seed + 1121u);
                break;
            }
            case ANCHOR_GARDEN: {
                // Orto vero: carote/cavoli/grano/zucche sulle file FARM_SOIL.
                int placed = 0;
                for (int dz = -7; dz <= 7 && placed < 34; dz++) for (int dx = -8; dx <= 8 && placed < 34; dx++) {
                    int x = ax + dx, z = az + dz;
                    if (x < 2 || x >= WORLD_X - 2 || z < 2 || z >= WORLD_Z - 2) continue;
                    int ty = heightMap[mapIdx(x, z)];
                    if (ty <= 0 || gridData[gridIdx(x, ty + 1, z)] != FARM_SOIL) continue;
                    float h = hash3D(x, ty, z, seed + 1201u);
                    if (h > 0.72f) continue;
                    uint8_t v = (h < 0.30f) ? SP_CARROT : ((h < 0.45f) ? SP_CABBAGE :
                                ((h < 0.60f) ? SP_WHEAT : SP_PUMPKIN));
                    if (addSmallPropGround(v, x, z, seed + 1211u, 0.95f, true)) placed++;
                }
                static const uint8_t v[] = {SP_BUCKET,SP_TOOL,SP_FLOWER_POT,SP_SACK,SP_PRODUCE_CRATE,SP_FLOWER_YELLOW,SP_SEEDLING};
                addSmallPropsNear(a, v, 7, 8, 6.0f, 11.0f, seed + 1221u);
                break;
            }
            case ANCHOR_WELL: {
                addSmallPropSurface(SP_BUCKET, ax + 3, az, a.baseY + 4, seed + 1301u);
                addSmallPropSurface(SP_LANTERN, ax - 3, az, a.baseY + 4, seed + 1303u, 0.9f);
                static const uint8_t v[] = {SP_JAR,SP_BUCKET,SP_FLOWER_PINK,SP_FLOWER_YELLOW,SP_STONES,SP_MOSS,SP_FLOWER_POT};
                addSmallPropsNear(a, v, 7, 8, 7.0f, 12.0f, seed + 1311u);
                break;
            }
            case ANCHOR_TENT: {
                static const uint8_t v[] = {SP_LANTERN,SP_CANDLE,SP_BOOKS,SP_BOTTLE,SP_SACK,SP_TOOL,SP_FLOWER_POT,SP_ROPE,SP_BREAD};
                addSmallPropsNear(a, v, 9, 10, 8.0f, 14.0f, seed + 1401u);
                break;
            }
            case ANCHOR_OVEN: {
                addSmallPropSurface(SP_JAR, ax + 4, az - 2, a.baseY + 3, seed + 1501u, 0.85f);
                addSmallPropSurface(SP_BOTTLE, ax + 7, az - 3, a.baseY + 3, seed + 1503u, 0.85f);
                addSmallPropSurface(SP_BREAD, ax + 6, az - 3, a.baseY + 3, seed + 1505u, 0.9f);
                static const uint8_t v[] = {SP_TOOL,SP_BUCKET,SP_SACK,SP_PRODUCE_CRATE,SP_JAR,SP_BREAD,SP_ROPE};
                addSmallPropsNear(a, v, 7, 8, 6.0f, 12.0f, seed + 1511u);
                break;
            }
            case ANCHOR_SMALLPROPS: {
                static const uint8_t v[] = {SP_BOOKS,SP_BOTTLE,SP_JAR,SP_CANDLE,SP_FLOWER_POT,SP_PRODUCE_CRATE,SP_POTION,SP_BREAD};
                addSmallPropsNear(a, v, 8, 10, 5.0f, 11.0f, seed + 1601u);
                break;
            }
            case ANCHOR_GATE: {
                static const uint8_t v[] = {SP_LANTERN,SP_TORCH,SP_STONES,SP_FLOWER_RED,SP_FLOWER_YELLOW,SP_MOSS};
                addSmallPropsNear(a, v, 6, 6, 7.0f, 13.0f, seed + 1701u);
                break;
            }
            case ANCHOR_STATUE: case ANCHOR_ARCH: case ANCHOR_RUINS: {
                static const uint8_t v[] = {SP_MOSS,SP_STONES,SP_TWIG,SP_LEAVES,SP_MUSHROOM,SP_FLOWER_PURPLE,SP_MOSS,SP_STONES,SP_LEAVES,SP_TWIG,SP_CANDLE,SP_LANTERN,SP_BOOKS,SP_BOTTLE,SP_JAR,SP_CRYSTAL_PURPLE};
                addSmallPropsNear(a, v, 16, (a.kind == ANCHOR_RUINS) ? 24 : 12,
                                  6.0f, (a.kind == ANCHOR_RUINS) ? 27.0f : 16.0f, seed + 1801u + a.kind * 101u);
                break;
            }
            case ANCHOR_PORTAL: case ANCHOR_ALTAR: {
                // Candele/cristalli/libri sulle piattaforme vere + anello a terra.
                static const uint8_t surf[] = {SP_CANDLE,SP_CRYSTAL_PURPLE,SP_CRYSTAL_CYAN,SP_BOOKS,SP_POTION,SP_LANTERN};
                int surfY = (a.kind == ANCHOR_PORTAL) ? a.baseY + 1 : a.baseY + 3;
                float ringR = (a.kind == ANCHOR_PORTAL) ? 11.0f : 6.5f;
                for (int i = 0; i < 12; i++) {
                    float ang = (float)i * 0.5236f + hash3D(ax, i, az, seed + 1901u) * 0.25f;
                    int x = ax + (int)roundf(cosf(ang) * ringR);
                    int z = az + (int)roundf(sinf(ang) * ringR);
                    addSmallPropSurface(surf[i % 6], x, z, surfY, seed + 1911u + (uint32_t)i * 19u, 0.92f);
                }
                static const uint8_t v[] = {SP_CRYSTAL_PURPLE,SP_CRYSTAL_CYAN,SP_MOSS,SP_STONES,SP_FLOWER_PURPLE,SP_MUSHROOM_GLOW,SP_MOSS,SP_STONES,SP_CRYSTAL_PURPLE,SP_CANDLE,SP_LANTERN};
                addSmallPropsNear(a, v, 11, 14, 14.0f, 24.0f, seed + 1921u + a.kind * 101u);
                break;
            }
            case ANCHOR_MINE: {
                static const uint8_t v[] = {SP_LANTERN,SP_TORCH,SP_TOOL,SP_CRATE,SP_BARREL,SP_SACK,SP_CRYSTAL_CYAN,SP_BUCKET,SP_ROPE,SP_STONES};
                addSmallPropsNear(a, v, 10, 10, 7.0f, 16.0f, seed + 2001u);
                break;
            }
            case ANCHOR_LAKE: {
                static const uint8_t v[] = {SP_REEDS,SP_STONES,SP_MOSS_STONE,SP_MOSS,SP_MUSHROOM,SP_FLOWER_PINK,SP_TWIG,SP_FERN};
                addSmallPropsNear(a, v, 8, 14, 11.0f, 19.0f, seed + 2101u);
                break;
            }
            default: break;
        }
    }

    // --- Cluster vegetazione: sottobosco hero 1/8 oltre lo scatter ---
    for (const ClusterSpot& c : gVegClusters) {
        DetailAnchor a{ANCHOR_LAKE, c.x, c.z, 0};
        static const uint8_t v[] = {SP_FERN,SP_GRASS_TALL,SP_BUSH,SP_BERRY_BUSH,SP_MUSHROOM,SP_MUSHROOM_GLOW,SP_FLOWER_PURPLE,SP_FLOWER_PINK,SP_LEAVES,SP_TWIG,SP_MOSS,SP_STONES,SP_SEEDLING,SP_CLOVER};
        addSmallPropsNear(a, v, 14, 40, 4.0f, c.r - 3.0f, seed + 2201u, 1.05f);
    }

    // --- Ambiente per bioma + bordi percorso/acqua ---
    for (int gz = 8; gz < WORLD_Z - 8; gz += 7) {
        for (int gx = 8; gx < WORLD_X - 8; gx += 7) {
            if ((int)gSmallProps.size() >= MAX_SMALL_PROP_INSTANCES) return;
            int x = gx + (int)(hash3D(gx, 41, gz, seed + 2301u) * 7.0f);
            int z = gz + (int)(hash3D(gx, 43, gz, seed + 2303u) * 7.0f);
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.84f || terrainTopBlock(x, z) != SLOPE) continue;
            float roll = hash3D(x, 47, z, seed + 2307u);
            float pick = hash3D(x, 53, z, seed + 2309u);
            uint8_t biome = biomeMap[idx];
            bool nearWater = false;
            for (int dz = -6; dz <= 6 && !nearWater; dz += 3)
                for (int dx = -6; dx <= 6; dx += 3) {
                    int nx = x + dx, nz = z + dz;
                    if (nx < 1 || nx >= WORLD_X - 1 || nz < 1 || nz >= WORLD_Z - 1) continue;
                    int nh = heightMap[mapIdx(nx, nz)];
                    if (nh > 0 && gridData[gridIdx(nx, nh + 1, nz)] == WATER) nearWater = true;
                }
            uint8_t v = SP_GRASS;
            float chance = 0.10f;
            if (nearWater) {
                chance = 0.30f;
                v = (pick < 0.42f) ? SP_REEDS : ((pick < 0.62f) ? SP_MOSS_STONE :
                    ((pick < 0.80f) ? SP_MOSS : SP_FLOWER_PINK));
            } else if (pathDistance[idx] > 23.0f && pathDistance[idx] < 44.0f && pick > 0.90f) {
                chance = 0.16f;
                v = (pick > 0.97f) ? SP_LANTERN : ((pick > 0.945f) ? SP_TORCH : SP_STONES);
            } else if (biome == BIOME_FOREST) {
                chance = 0.15f;
                v = (pick < 0.22f) ? SP_FERN : ((pick < 0.38f) ? SP_MUSHROOM :
                    ((pick < 0.50f) ? SP_TWIG : ((pick < 0.62f) ? SP_LEAVES :
                    ((pick < 0.74f) ? SP_MOSS : ((pick < 0.86f) ? SP_BUSH : SP_MUSHROOM_GLOW)))));
            } else if (biome == BIOME_CRYSTAL) {
                chance = 0.13f;
                v = (pick < 0.30f) ? SP_CRYSTAL_CYAN : ((pick < 0.48f) ? SP_CRYSTAL_PURPLE :
                    ((pick < 0.68f) ? SP_STONES : ((pick < 0.84f) ? SP_MOSS_STONE : SP_MUSHROOM_GLOW)));
            } else if (biome == BIOME_PORTAL) {
                chance = 0.14f;
                v = (pick < 0.28f) ? SP_CRYSTAL_PURPLE : ((pick < 0.46f) ? SP_FLOWER_PURPLE :
                    ((pick < 0.54f) ? SP_CANDLE : ((pick < 0.78f) ? SP_MOSS : SP_MUSHROOM_GLOW)));
            } else {
                chance = 0.11f;
                v = (pick < 0.16f) ? SP_FLOWER_RED : ((pick < 0.30f) ? SP_FLOWER_YELLOW :
                    ((pick < 0.42f) ? SP_CLOVER : ((pick < 0.54f) ? SP_SEEDLING :
                    ((pick < 0.68f) ? SP_GRASS : ((pick < 0.80f) ? SP_GRASS_TALL :
                    ((pick < 0.88f) ? SP_DRY_GRASS : ((pick < 0.96f) ? SP_STONES : SP_BERRY_BUSH)))))));
            }
            if (roll > chance) continue;
            addSmallPropGround(v, x, z, seed + 2311u, 1.0f, false, true);
        }
    }
}

// Colonna spezzata singola per cluster rovine
static void placeBrokenColumn(int x, int z, int height, uint32_t seed) {
    if (x < 2 || x >= WORLD_X - 2 || z < 2 || z >= WORLD_Z - 2) return;
    if (terrainTopBlock(x, z) != SLOPE) return;
    int ty = heightMap[mapIdx(x, z)];
    for (int dz = -1; dz <= 1; dz++) for (int dx = -1; dx <= 1; dx++) {
        int tx = x + dx, tz = z + dz;
        int gy = heightMap[mapIdx(tx, tz)];
        for (int y = gy + 1; y <= ty; y++) decoSet(tx, y, tz, ROCK_DARK);
        decoSet(tx, ty + 1, tz, STONE_BRICK); // basamento
    }
    for (int y = 2; y <= height; y++) {
        int shrink = (y > height - 2) ? 0 : 1; // cima irregolare
        for (int dz = -shrink; dz <= shrink; dz++) for (int dx = -shrink; dx <= shrink; dx++) {
            if (y == height && hash3D(x + dx, y, z + dz, seed) < 0.45f) continue;
            uint8_t m = (hash3D(x + dx, ty + y, z + dz, seed + 3u) < 0.24f) ? MOSS
                      : ((y % 3 == 0) ? ROCK_DARK : STONE_BRICK);
            decoSet(x + dx, ty + y, z + dz, m);
        }
    }
    // Basamento modanato, scanalature verticali, tamburo caduto accanto
    for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++)
        decoSet(x + dx, ty + 1, z + dz, ((dx + dz) & 1) ? STONE_WORN : STONE_LIGHT);
    for (int y = 2; y <= height; y++) {
        decoPaint(x, ty + y, z - 1, STONE_WORN);
        if (y % 3 == 0) decoPaint(x - 1, ty + y, z - 1, MORTAR);
    }
    decoBox(x + 3, ty + 1, z + 1, x + 5, ty + 2, z + 2, STONE_WORN);
    decoPaint(x + 4, ty + 2, z + 1, MOSS);
    if (height >= 8) placeVineStrand(x + 1, ty + height - 1, z, std::min(5, height - 3));
    circleOcc(x, z, 2, true);
}


// Rovine esplorabili: cortile con muri bassi rotti, scale, bracieri, cassa
// tesoro e bocca dungeon. L'interno non e' scavato nella heightmap: viene
// caricato come environment separato, cosi' niente buchi/collisioni strane.
static void placeRuinDungeonEntrance(int cx, int cz, int baseY, uint32_t seed) {
    int ex = cx, ez = cz + 21;
    // Piattaforma/cortile leggibile e calpestabile attorno alla bocca.
    for (int dz = -7; dz <= 7; dz++) for (int dx = -10; dx <= 10; dx++) {
        int tx = ex + dx, tz = ez + dz;
        if (tx < 2 || tx >= WORLD_X - 2 || tz < 2 || tz >= WORLD_Z - 2) continue;
        if (pathMask[mapIdx(tx, tz)] > 0.01f) continue;
        int ty = heightMap[mapIdx(tx, tz)];
        if (ty <= 0 || abs(ty - baseY) > 4) continue;
        uint8_t m = (hash3D(tx, 7, tz, seed) < 0.22f) ? MOSS :
                    ((hash3D(tx, 8, tz, seed) < 0.5f) ? STONE_WORN : STONE_LIGHT);
        decoSet(tx, ty + 1, tz, m);
        occMark(tx, tz, false);
    }
    // Muri laterali rotti: stanze laterali aperte da esplorare, non corridoio unico.
    for (int dz = -6; dz <= 6; dz++) {
        if (abs(dz) < 3) continue; // varchi laterali
        for (int side = -1; side <= 1; side += 2) {
            int tx = ex + side * 10, tz = ez + dz;
            int ty = heightMap[mapIdx(tx, tz)];
            int h = 3 + (int)(hash3D(tx, 3, tz, seed) * 5.0f);
            for (int y = 1; y <= h; y++)
                decoSet(tx, ty + y, tz, (y == h || hash3D(tx, y, tz, seed) < 0.25f) ? MOSS : STONE_BRICK);
            occMark(tx, tz, true);
        }
    }
    // Scale che scendono verso la bocca nera/violacea sotto l'arco.
    for (int step = 0; step < 6; step++) {
        int tz = ez + 5 - step;
        int ty = baseY + 2 - step / 2;
        for (int dx = -4; dx <= 4; dx++) decoSet(ex + dx, ty, tz, (step % 2) ? STONE_WORN : STONE_LIGHT);
    }
    // Bocca dungeon: pannello scuro con nucleo viola, incorniciato.
    for (int y = 1; y <= 10; y++) for (int dx = -4; dx <= 4; dx++) {
        uint8_t m = (abs(dx) <= 2 && y >= 2 && y <= 8) ? PORTAL_CORE :
                    ((abs(dx) == 4 || y == 10) ? STONE_LIGHT : ROCK_DARK);
        decoSet(ex + dx, baseY + y, ez - 2, m);
    }
    for (int side = -1; side <= 1; side += 2) {
        int px = ex + side * 6;
        for (int y = 1; y <= 13; y++)
            decoSet(px, baseY + y, ez - 2, (y % 4 == 0) ? MORTAR : STONE_BRICK);
        decoBox(px - 1, baseY + 13, ez - 3, px + 1, baseY + 14, ez - 1, STONE_LIGHT);
        decoPaint(px, baseY + 8, ez - 1, MOSS);
        occMark(px, ez - 2, true);
    }
    decoBox(ex - 7, baseY + 14, ez - 3, ex + 7, baseY + 15, ez - 1, STONE_BRICK);
    decoBox(ex - 5, baseY + 16, ez - 2, ex + 5, baseY + 16, ez - 2, MOSS);
    // Bracieri e torciere ai lati delle scale.
    for (int side = -1; side <= 1; side += 2) {
        int bx = ex + side * 7, bz = ez + 4;
        int by = heightMap[mapIdx(bx, bz)] + 1;
        decoBox(bx - 1, by + 1, bz - 1, bx + 1, by + 2, bz + 1, IRON);
        decoSet(bx, by + 3, bz, EMBER); decoSet(bx, by + 4, bz, LANTERN);
        addLight(Vector3{(bx + 0.5f) * CUBE_SIZE, (by + 4) * CUBE_SIZE, (bz + 0.5f) * CUBE_SIZE},
                 Color{255, 178, 92, 255}, 4.2f, 1.15f, LIGHT_LANTERN, hash3D(bx, 0, bz, seed) * 6.0f, 2.0f);
        occMark(bx, bz, true);
    }
    addLight(Vector3{(ex + 0.5f) * CUBE_SIZE, (baseY + 6) * CUBE_SIZE, (ez - 1) * CUBE_SIZE},
             Color{176, 112, 255, 255}, 5.0f, 1.2f, LIGHT_PORTAL, 1.0f, 1.0f);
    // Cassa tesoro laterale (loot placeholder di superficie).
    int tx = ex - 8, tz = ez - 4, ty = heightMap[mapIdx(tx, tz)] + 1;
    decoBox(tx, ty + 1, tz, tx + 3, ty + 2, tz + 2, WOOD_DARK);
    decoBox(tx, ty + 3, tz, tx + 3, ty + 3, tz + 2, WOOD);
    decoSet(tx + 1, ty + 2, tz + 2, BRASS); decoSet(tx + 2, ty + 2, tz + 2, BRASS);
    occMark(tx + 1, tz + 1, true);
    gDungeonEntrances.push_back(DungeonEntrance{(float)ex, (float)(ez + 3), baseY, 0});
    addDetailAnchor(ANCHOR_RUINS, (float)ex, (float)ez, baseY);
}

// Cluster rovine v3: punto riconoscibile con MOLTE rovine insieme:
// rovine centrali + colonne spezzate, arco/statua, pavimento pietra muschioso,
// cristalli, torce, massi, rampicanti. Non sparse a caso sulla mappa.
static void placeRuinCluster(int cx, int cz, int baseY, uint32_t seed, Rng& rng) {
    gRuinClusters.push_back(ClusterSpot{ (float)cx, (float)cz, 34.0f });
    addDetailAnchor(ANCHOR_RUINS, (float)cx, (float)cz, baseY);
    // pavimento in pietra irregolare sotto il cluster
    for (int dz = -24; dz <= 24; dz++) for (int dx = -24; dx <= 24; dx++) {
        float d = hypotf((float)dx, (float)dz);
        if (d > 24.0f) continue;
        int tx = cx + dx, tz = cz + dz;
        if (tx < 1 || tx >= WORLD_X - 1 || tz < 1 || tz >= WORLD_Z - 1) continue;
        size_t idx = mapIdx(tx, tz);
        if (terrainTopBlock(tx, tz) != SLOPE || pathMask[idx] > 0.01f) continue;
        float cover = 1.0f - d / 26.0f;
        if (hash3D(tx, 0, tz, seed + 41u) > cover * 0.58f) continue;
        int ty = heightMap[idx];
        if (abs(ty - baseY) > 3) continue;
        decoSet(tx, ty + 1, tz, (hash3D(tx, 1, tz, seed + 43u) < 0.36f) ? MOSS : ((hash3D(tx, 2, tz, seed + 44u) < 0.5f) ? ROCK : ROCK_DARK));
        occMark(tx, tz, false);
    }
    placeRuins(cx, cz, baseY, seed);
    placeRuinDungeonEntrance(cx, cz, baseY, seed + 71u);
    // colonne spezzate attorno, altezze diverse
    const int colOff[6][2] = { {-19,-11}, {18,-13}, {-16,14}, {20,11}, {-6,-20}, {7,19} };
    for (int i = 0; i < 6; i++) {
        int x = cx + colOff[i][0] + (int)rng.range(-3.0f, 3.0f);
        int z = cz + colOff[i][1] + (int)rng.range(-3.0f, 3.0f);
        if (pathDistance[mapIdx(std::clamp(x,1,WORLD_X-2), std::clamp(z,1,WORLD_Z-2))] < 26.0f) continue;
        placeBrokenColumn(x, z, 5 + (int)rng.range(0.0f, 11.0f), seed + (uint32_t)i * 17u);
    }
    // colonna caduta: segmenti orizzontali a terra
    {
        int fx = cx - 12, fz = cz + 6;
        for (int i = 0; i < 9; i++) {
            int tx = fx + i, tz = fz + (i / 4);
            if (terrainTopBlock(tx, tz) != SLOPE) continue;
            int ty = heightMap[mapIdx(tx, tz)];
            decoSet(tx, ty + 1, tz, (i % 3 == 0) ? MOSS : STONE_BRICK);
            if (i % 3 != 2) decoSet(tx, ty + 2, tz, ROCK);
            occMark(tx, tz, true);
        }
    }
    // arco o statua come landmark del cluster (alternati dal seed)
    if ((seed & 1u) == 0) placeStoneArch(cx + 2, cz - 17, baseY, seed + 51u);
    else placeStatue(cx - 3, cz + 17, baseY, seed + 53u);
    placeCrystalCluster(cx + 14, cz + 16, seed + 57u, true, 0.9f, true);
    placeCrystalCluster(cx - 15, cz - 16, seed + 59u, false, 0.75f, true);
    placeBoulder(cx + 11, cz - 6, heightMap[mapIdx(cx + 11, cz - 6)], seed + 61u, 0.8f);
    placeBoulder(cx - 10, cz + 12, heightMap[mapIdx(cx - 10, cz + 12)], seed + 63u, 0.65f);
    // torce del cluster
    const int torchOff[4][2] = { {-13,-4}, {13,4}, {-4,15}, {5,-15} };
    for (int i = 0; i < 4; i++) {
        int tx = cx + torchOff[i][0], tz = cz + torchOff[i][1];
        if (terrainTopBlock(tx, tz) == SLOPE && !decoOccupancy[mapIdx(tx, tz)])
            placeTorchPost(tx, tz, heightMap[mapIdx(tx, tz)], (i % 2) == 0);
    }
    decoStats.ruinClusters++;
}


// Ingressi superficie per dungeon-bioma separati. Strutture leggibili e
// coerenti col luogo; l'interno non occupa la heightmap di superficie.
static bool findBiomeEntranceSite(Vector2 anchor, int kind, int& outX, int& outZ, int& outBase) {
    int bestScore = 1000000000;
    for (int dz = -96; dz <= 96; dz += 4) for (int dx = -96; dx <= 96; dx += 4) {
        int cx = (int)anchor.x + dx, cz = (int)anchor.y + dz;
        if (cx < 24 || cx >= WORLD_X - 24 || cz < 24 || cz >= WORLD_Z - 24) continue;
        size_t idx = mapIdx(cx, cz);
        if (shapeMask[idx] < 0.82f || terrainTopBlock(cx, cz) != SLOPE) continue;
        if (pathMask[idx] > 0.02f || pathDistance[idx] < 24.0f) continue;
        bool farEntrance = true;
        for (const DungeonEntrance& e : gDungeonEntrances)
            if (hypotf((float)cx - e.x, (float)cz - e.z) < 72.0f) farEntrance = false;
        if (!farEntrance) continue;
        int base = heightMap[idx], minH = base, maxH = base, occupied = 0, bad = 0;
        for (int oz = -9; oz <= 9; oz += 3) for (int ox = -11; ox <= 11; ox += 3) {
            int tx = cx + ox, tz = cz + oz; size_t ti = mapIdx(tx, tz);
            if (shapeMask[ti] < 0.72f || terrainTopBlock(tx, tz) != SLOPE || pathMask[ti] > 0.03f) bad++;
            if (decoOccupancy[ti]) occupied++;
            minH = std::min(minH, heightMap[ti]); maxH = std::max(maxH, heightMap[ti]);
        }
        if (bad > 5 || maxH - minH > 10) continue;
        int score = (int)hypotf((float)dx, (float)dz) * 3 + occupied * 9 + (maxH - minH) * 5;
        if (kind == 1 && biomeMap[idx] != BIOME_FOREST) score += 180;
        if (kind == 3 && biomeMap[idx] != BIOME_PORTAL) score += 120;
        if (score < bestScore) { bestScore = score; outX = cx; outZ = cz; outBase = base; }
    }
    return bestScore < 1000000000;
}
static void placeBiomeDungeonEntrance(int cx, int cz, int baseY, int kind, uint32_t seed) {
    uint8_t floorA = kind==1?GRASS:(kind==2?ROCK:(kind==4?SAND:STONE_WORN));
    uint8_t floorB = kind==1?MOSS:(kind==2?STONE_WORN:(kind==4?TILE_LIGHT:STONE_BRICK));
    uint8_t pillar = kind==1?BARK:(kind==2?ROCK_DARK:STONE_BRICK);
    uint8_t trim = kind==1?LEAVES_LIGHT:(kind==2?SNOW:(kind==4?BRASS:CLOTH_BLUE));
    uint8_t core = kind==1?MUSHROOM_GLOW:(kind==2?WINDOW_AMBER:(kind==4?CRYSTAL_PURPLE:WINDOW_CORE));
    // Piattaforma ellittica calpestabile, con bordo materiale del bioma.
    for (int dz = -8; dz <= 8; dz++) for (int dx = -12; dx <= 12; dx++) {
        float e = (dx/12.0f)*(dx/12.0f) + (dz/8.0f)*(dz/8.0f);
        if (e > 1.0f) continue;
        int tx = cx + dx, tz = cz + dz;
        if (pathMask[mapIdx(tx,tz)] > 0.02f) continue;
        int ty = heightMap[mapIdx(tx,tz)];
        if (ty <= 0 || abs(ty-baseY) > 6) continue;
        uint8_t m = e > 0.78f ? trim : ((hash3D(tx,4,tz,seed)<0.28f)?floorB:floorA);
        if (kind==3 && e>0.90f) m=CLOUD;
        decoSet(tx, ty+1, tz, m); occMark(tx,tz,false);
    }
    // Arco/portale verticale incassato, nucleo luminoso a gradiente.
    for (int y=1;y<=11;y++) for (int dx=-4;dx<=4;dx++) {
        uint8_t m = (abs(dx)<=2 && y>=2 && y<=9) ? core :
                    ((abs(dx)==4||y==11)?trim:pillar);
        if (kind==3 && abs(dx)<=1 && y>=4 && y<=8) m=PORTAL_CORE;
        if (kind==1 && abs(dx)<=1 && y>=4 && y<=8) m=CRYSTAL_CYAN;
        if (kind==4 && abs(dx)<=1 && y>=4 && y<=8) m=PORTAL_CORE;
        decoSet(cx+dx, baseY+y, cz-3, m);
    }
    for (int side=-1;side<=1;side+=2) {
        int px=cx+side*6;
        for (int y=1;y<=14;y++) for (int dz=-1;dz<=1;dz++) for (int dx=-1;dx<=1;dx++) {
            uint8_t m=pillar;
            if (kind==2 && y%5==0) m=ORE;
            if (kind==3 && y%4==0) m=STONE_WORN;
            if (kind==1 && y>10 && abs(dx)+abs(dz)<2) m=LEAVES;
            decoSet(px+dx,baseY+y,cz-3+dz,m);
        }
        decoBox(px-2,baseY+14,cz-5,px+2,baseY+15,cz-1,trim);
        if (kind==3) { // cuspide castello
            decoBox(px-1,baseY+16,cz-4,px+1,baseY+17,cz-2,CLOTH_BLUE);
            decoSet(px,baseY+18,cz-3,BRASS);
        }
        if (kind==1) for(int dz=-2;dz<=2;dz++)for(int dx=-2;dx<=2;dx++)
            if(abs(dx)+abs(dz)<4) decoSet(px+dx,baseY+16,cz-3+dz,(dx+dz)%2?LEAVES:LEAVES_LIGHT);
        if (kind==2) decoBox(px-1,baseY+16,cz-4,px+1,baseY+16,cz-2,SNOW);
        occMark(px,cz-3,true);
        // Lanterne calde ai lati del passaggio.
        int bx=cx+side*8,bz=cz+3,by=heightMap[mapIdx(bx,bz)]+1;
        decoBox(bx,by+1,bz,bx,by+4,bz,WOOD_DARK);
        decoSet(bx,by+5,bz,LANTERN); decoSet(bx,by+6,bz,kind==3?BRASS:IRON);
        addLight(Vector3{(bx+0.5f)*CUBE_SIZE,(by+5)*CUBE_SIZE,(bz+0.5f)*CUBE_SIZE},
                 Color{255,184,96,255},4.4f,1.1f,LIGHT_LANTERN,hash3D(bx,0,bz,seed)*6.0f,0.0f);
        occMark(bx,bz,true);
    }
    decoBox(cx-7,baseY+14,cz-4,cx+7,baseY+15,cz-2,kind==1?WOOD_DARK:(kind==2?ROCK:STONE_WORN));
    if (kind==1) {
        for(int dx=-8;dx<=8;dx+=2) decoSet(cx+dx,baseY+16,cz-3,(dx%4==0)?FLOWER_PINK:LEAVES_LIGHT);
        for(int side=-1;side<=1;side+=2) {
            decoSet(cx+side*10,baseY+2,cz+1,MUSHROOM_GLOW);
            decoSet(cx+side*10,baseY+3,cz+1,FLOWER_PURPLE);
        }
    } else if (kind==2) {
        for(int dx=-7;dx<=7;dx+=3) decoSet(cx+dx,baseY+16,cz-3,SNOW);
        decoBox(cx-10,baseY+1,cz+2,cx-8,baseY+3,cz+4,ORE);
        decoBox(cx+8,baseY+1,cz+2,cx+10,baseY+2,cz+4,ROCK);
    } else {
        for(int dx=-6;dx<=6;dx+=3) { decoSet(cx+dx,baseY+16,cz-3,WINDOW_AMBER); }
        for(int side=-1;side<=1;side+=2) {
            decoBox(cx+side*10-1,baseY+1,cz+2,cx+side*10+1,baseY+2,cz+4,CLOUD);
            decoSet(cx+side*10,baseY+3,cz+3,CLOUD);
        }
    }
    Color lc = kind==1?Color{112,240,196,255}:(kind==2?Color{255,166,76,255}:Color{255,224,150,255});
    addLight(Vector3{(cx+0.5f)*CUBE_SIZE,(baseY+7)*CUBE_SIZE,(cz-1)*CUBE_SIZE},
             lc,5.4f,1.2f,kind==3?LIGHT_WINDOW:LIGHT_PORTAL,1.0f,0.0f);
    gDungeonEntrances.push_back(DungeonEntrance{(float)cx,(float)(cz+4),baseY,kind});
    printf("BIOME_DUNGEON_ENTRANCE kind=%d at=%d,%d base=%d\n",kind,cx,cz,baseY);
}
static void placeBiomeDungeonEntrances(uint32_t seed, Vector2 start) {
    int x=0,z=0,base=0;
    Vector2 forestAnchor = gVegClusters.empty() ? start : Vector2{gVegClusters[0].x,gVegClusters[0].z};
    if (findBiomeEntranceSite(forestAnchor,1,x,z,base)) placeBiomeDungeonEntrance(x,z,base,1,seed+1001u);
    Vector2 mountainAnchor = mountainCaves.empty() ? start : mountainCaves[0].entrance;
    if (findBiomeEntranceSite(mountainAnchor,2,x,z,base)) placeBiomeDungeonEntrance(x,z,base,2,seed+2001u);
    Vector2 celestialAnchor = gPortalSiteOk ? gPortalSite : start;
    if (findBiomeEntranceSite(celestialAnchor,3,x,z,base)) placeBiomeDungeonEntrance(x,z,base,3,seed+3001u);
    Vector2 timeAnchor = gRuinClusters.empty() ? start : Vector2{gRuinClusters[0].x,gRuinClusters[0].z};
    if (findBiomeEntranceSite(timeAnchor,4,x,z,base)) placeBiomeDungeonEntrance(x,z,base,4,seed+4001u);
}

// Cluster vegetazione alta fittissima v3: boschetti densi con alberi alti,
// cespugli, felci/erba alta; radure e percorso restano liberi (falloff).
static void placeDenseVegetationClusters(uint32_t seed, Vector2 start, Rng& rng) {
    int placed = 0;
    for (int attempt = 0; attempt < 3000 && placed < 7; attempt++) {
        int cx = (int)rng.range(70.0f, (float)WORLD_X - 70.0f);
        int cz = (int)rng.range(70.0f, (float)WORLD_Z - 70.0f);
        size_t idx = mapIdx(cx, cz);
        if (shapeMask[idx] < 0.92f || terrainTopBlock(cx, cz) != SLOPE) continue;
        if (pathDistance[idx] < 62.0f) continue;
        if (hypotf((float)cx - start.x, (float)cz - start.y) < 90.0f) continue;
        if (gPortalSiteOk && hypotf((float)cx - gPortalSite.x, (float)cz - gPortalSite.y) < 70.0f) continue;
        uint8_t b = biomeMap[idx];
        if (b == BIOME_CRYSTAL) continue;
        bool far = true;
        for (const ClusterSpot& c : gVegClusters) if (hypotf((float)cx - c.x, (float)cz - c.z) < 150.0f) far = false;
        for (const ClusterSpot& c : gRuinClusters) if (hypotf((float)cx - c.x, (float)cz - c.z) < 85.0f) far = false;
        if (!far) continue;
        const float R = 36.0f;
        gVegClusters.push_back(ClusterSpot{ (float)cx, (float)cz, R });
        // alberi alti fitti: griglia 8 celle con jitter, densita' a campana
        for (int gz = -36; gz <= 36; gz += 8) for (int gx = -36; gx <= 36; gx += 8) {
            int x = cx + gx + (int)rng.range(-3.0f, 3.0f);
            int z = cz + gz + (int)rng.range(-3.0f, 3.0f);
            float d = hypotf((float)(x - cx), (float)(z - cz));
            if (d > R) continue;
            if (x < 30 || x >= WORLD_X - 30 || z < 30 || z >= WORLD_Z - 30) continue;
            size_t ii = mapIdx(x, z);
            if (shapeMask[ii] < 0.88f || pathMask[ii] > 0.015f || pathDistance[ii] < 34.0f) continue;
            if (decoOccupancy[ii] != 0 || terrainTopBlock(x, z) != SLOPE) continue;
            float density = 1.0f - (d / R) * (d / R);
            if (rng.f() > 0.25f + density * 0.72f) continue;
            int ty = heightMap[ii];
            if (decoStats.voxels > MAX_STATIC_DECORATION_VOXELS - 6000) continue;
            if (b == BIOME_FOREST && rng.f() < 0.55f)
                placePineTree(x, z, ty, 26 + (int)rng.range(0.0f, 16.0f), seed);
            else
                placeOakTree(x, z, ty, 24 + (int)rng.range(0.0f, 14.0f), rng.f() < 0.05f, rng.f() < 0.10f, seed);
        }
        // sottobosco: cespugli + erba alta fitta
        for (int gz = -34; gz <= 34; gz += 6) for (int gx = -34; gx <= 34; gx += 6) {
            int x = cx + gx + (int)rng.range(-2.0f, 2.0f);
            int z = cz + gz + (int)rng.range(-2.0f, 2.0f);
            float d = hypotf((float)(x - cx), (float)(z - cz));
            if (d > R - 2.0f) continue;
            if (x < 10 || x >= WORLD_X - 10 || z < 10 || z >= WORLD_Z - 10) continue;
            size_t ii = mapIdx(x, z);
            if (shapeMask[ii] < 0.86f || pathMask[ii] > 0.015f || decoOccupancy[ii] != 0) continue;
            if (terrainTopBlock(x, z) != SLOPE) continue;
            float density = 1.0f - (d / R) * (d / R);
            float roll = rng.f();
            if (roll < density * 0.42f) placeBush(x, z, heightMap[ii], seed, rng.f() < 0.3f);
            else if (roll < density * 0.95f) placeGrassTuft(x, z, seed, true);
        }
        placed++;
        decoStats.vegClusters++;
    }
}

// Ponti v3: cerca attraversamenti VERI. Sponda solida -> run di acqua o
// void/burrone 8..24 celle -> sponda solida, quote compatibili, larghezza
// libera. Se non esiste attraversamento valido, nessun ponte decorativo.
static void tryPlaceBridges(uint32_t seed, Rng& rng) {
    const int dirs[4][2] = { {1,0}, {-1,0}, {0,1}, {0,-1} };
    struct Cand { int x, z, dirX, dirZ, len, deckY, kind; };
    std::vector<Cand> cands;
    auto isGap = [&](int gx, int gz) -> int {
        if (gx < 2 || gx >= WORLD_X - 2 || gz < 2 || gz >= WORLD_Z - 2) return 0;
        size_t gi = mapIdx(gx, gz);
        int gh = heightMap[gi];
        if (gh > 0 && gh + 1 < WORLD_Y) {
            uint8_t above = gridData[gridIdx(gx, gh + 1, gz)];
            if (above == WATER || above == WATER_FOAM) return 1;
        }
        if (shapeMask[gi] < 0.02f) return 2;
        return 0;
    };
    for (int attempt = 0; attempt < 90000; attempt++) {
        int x = (int)rng.range(50.0f, (float)WORLD_X - 50.0f);
        int z = (int)rng.range(50.0f, (float)WORLD_Z - 50.0f);
        int di = (int)(rng.f() * 4.0f) % 4;
        int dirX = dirs[di][0], dirZ = dirs[di][1];
        size_t idx = mapIdx(x, z);
        if (terrainTopBlock(x, z) != SLOPE || pathDistance[idx] < 30.0f) continue;
        int bankA = heightMap[idx];
        int gapKind = isGap(x + dirX, z + dirZ);
        if (gapKind == 0) continue;
        int len = 0;
        while (len < 26 && isGap(x + dirX * (len + 1), z + dirZ * (len + 1)) == gapKind) len++;
        if (len < 11 || len > 24) continue; // attraversamento vero, non bordo pozza
        int bx = x + dirX * (len + 1), bz = z + dirZ * (len + 1);
        if (bx < 2 || bx >= WORLD_X - 2 || bz < 2 || bz >= WORLD_Z - 2) continue;
        if (terrainTopBlock(bx, bz) != SLOPE) continue;
        int bankB = heightMap[mapIdx(bx, bz)];
        if (abs(bankA - bankB) > 3) continue;
        if (pathDistance[mapIdx(bx, bz)] < 30.0f) continue;
        bool ok = true;
        int gapCells = 0;
        for (int i = 1; i <= len && ok; i++) {
            int gx = x + dirX * i, gz = z + dirZ * i;
            if (pathMask[mapIdx(gx, gz)] > 0.02f) ok = false;
            if (isGap(gx, gz) == gapKind) gapCells++;
        }
        if (!ok || gapCells < len - 1) continue;
        cands.push_back(Cand{ x, z, dirX, dirZ, len, std::max(bankA, bankB) + 2, gapKind });
    }
    // preferisci gli attraversamenti piu' lunghi/centrali, max 2 lontani
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b){ return a.len > b.len; });
    std::vector<Vector2> done;
    for (const Cand& c : cands) {
        if ((int)done.size() >= 2) break;
        bool far = true;
        for (const Vector2& d : done) if (hypotf((float)c.x - d.x, (float)c.z - d.y) < 160.0f) far = false;
        if (!far) continue;
        placeBridgeSpan(c.x + c.dirX, c.z + c.dirZ, c.deckY, c.dirX, c.dirZ, c.len, seed);
        done.push_back(Vector2{ (float)c.x, (float)c.z });
        printf("BRIDGE kind=%s at=%d,%d dir=%d,%d len=%d deckY=%d\n",
               c.kind == 1 ? "water" : "void", c.x, c.z, c.dirX, c.dirZ, c.len, c.deckY);
    }
    printf("BRIDGES placed=%d candidates=%d\n", (int)done.size(), (int)cands.size());
}

// Genera tutte le decorazioni della mappa: prima i landmark, poi le
// decorazioni sparse, infine i dettagli nelle grotte.

// ----------------------------------------------------------------------------
// Grafica AAA: fiumi, landmark, villaggi per bioma, rovine uniche,
// isole fluttuanti, nuvole volumetriche voxel, pozzanghere.
// Tutto voxel, deterministico da seed, fuori dal percorso rosso.
// ----------------------------------------------------------------------------
static Vector2 gGiantTreeSpot{0,0}, gRiverSpot{0,0}, gIslandSpot{0,0};
static int gIslandTopY = 96;
static bool gGiantTreeOk=false, gRiverOk=false, gIslandOk=false;

// Fiume vero: polilinea sinuosa da un lago verso il bordo, canale shallow
// con sponde sabbia/muschio; salta il percorso rosso (ponti esistenti sopra).
static void placeRiver(uint32_t seed, Rng& rng) {
    if (gLakeSpots.empty()) return;
    int totalPainted = 0;
    for (int attempt = 0; attempt < 6 && !gRiverOk; attempt++) {
    Vector2 a = gLakeSpots[(size_t)attempt % gLakeSpots.size()];
    float ang = rng.range(0.0f, 6.2831853f);
    Vector2 b = { a.x + cosf(ang) * 520.0f, a.y + sinf(ang) * 380.0f };
    int painted = 0;
    for (int i = 0; i <= 220; i++) {
        float t = (float)i / 220.0f;
        float sway = sinf(t * 9.0f + (float)(seed % 17)) * 46.0f * sinf(t * 3.14159f);
        float px = a.x + (b.x - a.x) * t + cosf(ang + 1.5708f) * sway;
        float pz = a.y + (b.y - a.y) * t + sinf(ang + 1.5708f) * sway;
        int cx = (int)px, cz = (int)pz;
        if (i > 70 && gRiverSpot.x == 0.0f && cx > 4 && cx < WORLD_X - 4 && cz > 4 && cz < WORLD_Z - 4 && shapeMask[mapIdx(cx,cz)] > 0.86f && terrainTopBlock(cx,cz) == SLOPE) { gRiverSpot = {(float)cx, (float)cz}; }
        for (int dz = -4; dz <= 4; dz++) for (int dx = -4; dx <= 4; dx++) {
            int x = cx + dx, z = cz + dz;
            if (x < 2 || x >= WORLD_X - 2 || z < 2 || z >= WORLD_Z - 2) continue;
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] < 0.80f || pathMask[idx] > 0.01f || pathDistance[idx] < 26.0f) continue;
            if (terrainTopBlock(x, z) != SLOPE || decoOccupancy[idx]) continue;
            float d = hypotf((float)dx, (float)dz) + (hash3D(x, 1, z, seed + 31u) - 0.5f) * 1.4f;
            int ty = heightMap[idx];
            if (d <= 2.2f) {
                if (decoSet(x, ty + 1, z, (hash3D(x, 2, z, seed) < 0.16f) ? WATER_FOAM : WATER)) painted++;
                occMark(x, z, false);
            } else if (d <= 3.6f && hash3D(x, 3, z, seed) < 0.55f) {
                decoSet(x, ty + 1, z, (biomeMap[idx] == BIOME_FOREST) ? MOSS : SAND);
                occMark(x, z, false);
            }
        }
    }
    totalPainted += painted;
    gRiverOk = painted > 120 || totalPainted > 220;
    printf("AAA_RIVER attempt=%d painted=%d ok=%d\n", attempt, painted, gRiverOk ? 1 : 0); fflush(stdout);
    }
    if (gRiverOk) decoStats.waterPools++;
}

// Albero gigante landmark: tronco a colonne, radici, chioma a blob, lanterne appese.
static void placeGiantTree(int cx, int cz, int baseY, uint32_t seed) {
    Rng rng = { seed ^ 0x61a77u };
    for (int y = 1; y <= 34; y++) {
        int r = (y < 6) ? 3 : ((y < 20) ? 2 : 1);
        for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++)
            if (dx * dx + dz * dz <= r * r + 1) decoSet(cx + dx, baseY + y, cz + dz, (hash3D(cx+dx,y,cz+dz,seed) < 0.3f) ? BARK : WOOD_DARK);
    }
    for (int i = 0; i < 7; i++) { // radici
        float a = (float)i * 0.8976f;
        decoLine(cx, baseY + 4, cz, cx + (int)roundf(cosf(a) * 10.0f), baseY + 1, cz + (int)roundf(sinf(a) * 10.0f), BARK);
    }
    for (int i = 0; i < 6; i++) { // rami principali
        float a = (float)i * 1.0472f + rng.range(-0.2f, 0.2f);
        int ex = cx + (int)roundf(cosf(a) * 15.0f), ez = cz + (int)roundf(sinf(a) * 15.0f);
        decoLine(cx, baseY + 30, cz, ex, baseY + 38, ez, WOOD_DARK);
        placeLeafBlob(ex, baseY + 41, ez, 8.5f, seed + (uint32_t)i * 13u, i == 2, baseY + 30, baseY + 50);
        decoSet(ex, baseY + 34, ez, LANTERN);
        addLight(Vector3{(ex + 0.5f) * CUBE_SIZE, (float)(baseY + 34) * CUBE_SIZE, (ez + 0.5f) * CUBE_SIZE},
                 Color{255, 198, 110, 255}, 3.6f, 0.95f, LIGHT_LANTERN, rng.range(0, 6.28f), 0.0f);
    }
    placeLeafBlob(cx, baseY + 46, cz, 11.0f, seed + 99u, false, baseY + 34, baseY + 58);
    placeLeafBlob(cx - 7, baseY + 42, cz + 5, 7.5f, seed + 7u, true, baseY + 34, baseY + 52);
    circleOcc(cx, cz, 4, true);
    treeSpots.push_back(TreeSpot{Vector2{(float)cx, (float)cz}, baseY + 34, 0});
    gGiantTreeSpot = {(float)cx, (float)cz}; gGiantTreeOk = true;
    decoStats.landmarks++; decoStats.trees++;
}

// Rovine uniche: 0 tempio, 1 cimitero, 2 osservatorio, 3 fortezza.
static void placeUniqueRuin(int cx, int cz, int baseY, int kind, uint32_t seed) {
    Rng rng = { seed ^ (uint32_t)(kind * 977 + 31) };
    if (kind == 0) { // tempio: gradinata, colonne, frontone rotto, altare cristallo
        for (int s = 0; s < 3; s++) decoBox(cx - 10 + s, baseY + 1 + s, cz - 8 + s, cx + 10 - s, baseY + 1 + s, cz + 8 - s, STONE_WORN);
        for (int dz = -6; dz <= 6; dz += 6) for (int dx = -8; dx <= 8; dx += 4) {
            int h = 8 + (int)rng.range(0, 5);
            decoBox(cx + dx, baseY + 4, cz + dz, cx + dx + 1, baseY + 4 + h, cz + dz + 1, STONE_LIGHT);
            decoBox(cx + dx - 1, baseY + 3, cz + dz - 1, cx + dx + 2, baseY + 3, cz + dz + 2, MORTAR);
        }
        decoBox(cx - 9, baseY + 15, cz - 7, cx + 2, baseY + 16, cz - 5, TILE_DARK);
        placeCrystalCluster(cx, cz, seed, true, 1.1f, true);
    } else if (kind == 1) { // cimitero: lapidi storte, cancello, lanterne, albero rosa
        for (int i = 0; i < 16; i++) {
            int x = cx + (int)rng.range(-9, 9), z = cz + (int)rng.range(-7, 7);
            int h = 2 + (int)rng.range(0, 3);
            decoBox(x, baseY + 1, z, x + 1, baseY + h, z, (i % 3) ? STONE_WORN : MORTAR);
            if (i % 4 == 0) decoSet(x, baseY + 1, z + 1, FLOWER_PURPLE);
        }
        placeFenceLine(cx - 10, cz - 8, cx + 10, cz - 8, seed);
        placeFenceLine(cx - 10, cz + 8, cx - 2, cz + 8, seed);
        placeFenceLine(cx + 2, cz + 8, cx + 10, cz + 8, seed);
        placeTorchPost(cx - 2, cz + 8, baseY, true);
        placeTorchPost(cx + 2, cz + 8, baseY, true);
        placeOakTree(cx + 7, cz - 5, baseY, 15, true, false, seed);
    } else if (kind == 2) { // osservatorio: torre, cupola, telescopio ottone, cristallo
        for (int y = 1; y <= 20; y++)
            for (int dz = -4; dz <= 4; dz++) for (int dx = -4; dx <= 4; dx++) {
                float d = hypotf((float)dx, (float)dz);
                if (d > 4.2f || d < 3.0f) continue;
                if (dz == 4 && dx == 0 && y <= 5) continue;
                decoSet(cx + dx, baseY + y, cz + dz, (y % 6 == 0) ? STONE_LIGHT : STONE_BRICK);
            }
        for (int s = 0; s <= 4; s++)
            for (int dz = -4 + s; dz <= 4 - s; dz++) for (int dx = -4 + s; dx <= 4 - s; dx++)
                if (hypotf((float)dx, (float)dz) <= 4.4f - s) decoSet(cx + dx, baseY + 21 + s, cz + dz, CLOTH_BLUE);
        decoLine(cx, baseY + 23, cz, cx + 7, baseY + 28, cz - 5, BRASS);
        decoSet(cx, baseY + 26, cz, CRYSTAL_CYAN);
        addLight(Vector3{(cx + 0.5f) * CUBE_SIZE, (float)(baseY + 26) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE},
                 Color{110, 220, 240, 255}, 4.0f, 1.0f, LIGHT_CRYSTAL_CYAN, 0.5f, 0.0f);
    } else { // fortezza: mura merlate, due torri, porta, stendardi
        for (int y = 1; y <= 9; y++)
            for (int dz = -9; dz <= 9; dz++) for (int dx = -11; dx <= 11; dx++) {
                if (abs(dx) != 11 && abs(dz) != 9) continue;
                if (dz == 9 && abs(dx) <= 2 && y <= 6) continue;
                decoSet(cx + dx, baseY + y, cz + dz, (hash3D(cx+dx,y,cz+dz,seed) < 0.25f) ? STONE_WORN : STONE_BRICK);
            }
        for (int dz = -9; dz <= 9; dz += 2) { decoSet(cx - 11, baseY + 10, cz + dz, STONE_LIGHT); decoSet(cx + 11, baseY + 10, cz + dz, STONE_LIGHT); }
        for (int dx = -11; dx <= 11; dx += 2) { decoSet(cx + dx, baseY + 10, cz - 9, STONE_LIGHT); decoSet(cx + dx, baseY + 10, cz + 9, STONE_LIGHT); }
        for (int s = -1; s <= 1; s += 2) {
            decoBox(cx + s * 11 - 2, baseY + 1, cz - 11, cx + s * 11 + 2, baseY + 15, cz - 7, STONE_BRICK);
            decoBox(cx + s * 11 - 3, baseY + 16, cz - 12, cx + s * 11 + 3, baseY + 16, cz - 6, ROOF_DARK);
            decoSet(cx + s * 11, baseY + 18, cz - 9, BANNER_PURPLE);
            decoSet(cx + s * 11, baseY + 17, cz - 9, BANNER_GOLD);
        }
        placeTorchPost(cx - 3, cz + 10, baseY, true);
        placeTorchPost(cx + 3, cz + 10, baseY, true);
    }
    circleOcc(cx, cz, 11, false);
    decoStats.ruins++; decoStats.landmarks++;
}

// Isola fluttuante piccola sopra il void vicino al bordo: cono rovescio,
// prato, albero/cristallo, cascata, cassa segreto.
static void placeFloatingIsland(int cx, int cz, int topY, uint32_t seed) {
    Rng rng = { seed ^ 0x151a9du };
    int R = 7 + (int)rng.range(0, 3);
    for (int y = 0; y <= 12; y++) {
        float r = (float)R * (1.0f - (float)y / 15.0f);
        for (int dz = -R; dz <= R; dz++) for (int dx = -R; dx <= R; dx++) {
            float d = hypotf((float)dx, (float)dz) + (hash3D(cx+dx, y, cz+dz, seed) - 0.5f) * 1.6f;
            if (d > r) continue;
            uint8_t id = (y == 0) ? GRASS : ((y <= 2) ? ((hash3D(cx+dx,y,cz+dz,seed+3u) < 0.4f) ? MOSS : CLIFF) : ((y % 3 == 0) ? ROCK_DARK : ROCK));
            decoSet(cx + dx, topY - y, cz + dz, id);
        }
    }
    placeOakTree(cx - 3, cz - 2, topY, 14, rng.f() < 0.4f, false, seed);
    placeCrystalCluster(cx + 4, cz + 3, seed, true, 0.9f, true);
    decoBox(cx + 2, topY + 1, cz - 4, cx + 3, topY + 2, cz - 3, WOOD);
    decoSet(cx + 2, topY + 3, cz - 4, BRASS);
    for (int y = 1; y <= 16; y++) decoSet(cx + R - 1, topY - y, cz + 2, WATERFALL);
    gIslandSpot = {(float)cx, (float)cz}; gIslandTopY = topY; gIslandOk = true;
    decoStats.landmarks++;
}

// Nuvole volumetriche voxel in superficie: lastre squadrate corpose a
// piu' altezze, lontane dallo spawn, stile Minecraft.
static void placeSurfaceClouds(uint32_t seed, Vector2 start) {
    Rng rng = { seed ^ 0xc10d5u };
    int placed = 0;
    for (int i = 0; i < 15; i++) {
        int cx = (int)rng.range(80.0f, (float)WORLD_X - 80.0f);
        int cz = (int)rng.range(80.0f, (float)WORLD_Z - 80.0f);
        if (hypotf((float)cx - start.x, (float)cz - start.y) < 150.0f) continue;
        int cy = 138 + (int)rng.range(0, 26);
        int w = 13 + (int)rng.range(0, 16), d = 8 + (int)rng.range(0, 10);
        for (int y = 0; y <= 1; y++)
            for (int dz = -d; dz <= d; dz++) for (int dx = -w; dx <= w; dx++) {
                float e = (float)(dx * dx) / (float)(w * w) + (float)(dz * dz) / (float)(d * d);
                float wob = (hash3D(cx + dx / 4, y, cz + dz / 4, seed + 5u) - 0.5f) * 0.55f;
                if (e + wob > 1.0f - (float)y * 0.30f) continue;
                decoSet(cx + dx, cy + y, cz + dz, (y == 1 || hash3D(cx+dx,y,cz+dz,seed) < 0.25f) ? CLOUD : CLOUD_SOFT);
            }
        placed++;
    }
    printf("AAA_CLOUDS clusters=%d\n", placed); fflush(stdout);
}

// Pozzanghere e dettagli bagnati in prato/foresta.
static void placePuddles(uint32_t seed, Rng& rng) {
    int placed = 0;
    for (int i = 0; i < 900 && placed < 26; i++) {
        int x = (int)rng.range(50.0f, (float)WORLD_X - 50.0f);
        int z = (int)rng.range(50.0f, (float)WORLD_Z - 50.0f);
        size_t idx = mapIdx(x, z);
        uint8_t b = biomeMap[idx];
        if (b != BIOME_MEADOW && b != BIOME_FOREST) continue;
        if (shapeMask[idx] < 0.86f || pathMask[idx] > 0.01f || decoOccupancy[idx]) continue;
        if (terrainTopBlock(x, z) != SLOPE) continue;
        int ty = heightMap[idx], r = 2 + (int)rng.range(0, 3);
        for (int dz = -r; dz <= r; dz++) for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dz * dz > r * r) continue;
            int tx = x + dx, tz = z + dz;
            if (terrainTopBlock(tx, tz) != SLOPE || decoOccupancy[mapIdx(tx, tz)]) continue;
            if (abs(heightMap[mapIdx(tx, tz)] - ty) > 1) continue;
            decoSet(tx, heightMap[mapIdx(tx, tz)] + 1, tz, WATER);
            occMark(tx, tz, false);
        }
        placed++;
    }
    printf("AAA_PUDDLES %d\n", placed); fflush(stdout);
}

static void generateDecorations(uint32_t seed, Vector2 start) {
    decoStats = DecoStats{};
    lightSources.clear();
    staticEmitters.clear();
    treeSpots.clear();
    gVegClusters.clear();
    gRuinClusters.clear();
    gBridgeSpots.clear();
    gLakeSpots.clear();
    gDetailAnchors.clear();
    gDungeonEntrances.clear();
    gHutSpotOk=gStallSpotOk=gWellSpotOk=gTentSpotOk=false;
    gOvenSpotOk=gStatueSpotOk=gArchSpotOk=gAltarSpotOk=gMineSpotOk=false;
    gGardenSpotOk=gDetailVillageSpotOk=false;
    gGiantTreeOk=gRiverOk=gIslandOk=false; gRiverSpot={0,0};
    decoOccupancy.assign((size_t)WORLD_X * WORLD_Z, 0);
    decoBlocked.assign((size_t)WORLD_X * WORLD_Z, 0);
    Rng rng = { seed ? (seed ^ 0xdec0421u) : 53u };

    // 1) LUOGHI PRINCIPALI (landmark), prima delle decorazioni sparse
    int hutX = 0, hutZ = 0, hutBase = 0;
    bool hasHut = findStructureSite(rng, 10, 14, BIOME_MEADOW, start, 36.0f, 150.0f,
                                    Vector2{ -1e9f, -1e9f }, 0.0f, hutX, hutZ, hutBase);
    if (hasHut) placeHut(hutX, hutZ, hutBase, seed);

    // bancarella, orto e recinti vicino alla casa
    if (hasHut) {
        int stX = 0, stZ = 0, stBase = 0;
        if (findStructureSite(rng, 7, 12, BIOME_MEADOW,
                              Vector2{ (float)hutX + 20.0f, (float)hutZ + 4.0f }, 6.0f, 34.0f,
                              Vector2{ (float)hutX, (float)hutZ }, 22.0f, stX, stZ, stBase)) {
            placeMarketStall(stX, stZ, stBase, seed);
            int cropX = stX - 12, cropZ = stZ + 2;
            if (placeCropPatch(cropX, cropZ, 7, 5, seed)) {
                placeFenceLine(cropX - 1, cropZ - 1, cropX + 7, cropZ - 1, seed);
                placeFenceLine(cropX - 1, cropZ + 5, cropX + 7, cropZ + 5, seed);
                placeFenceLine(cropX - 1, cropZ - 1, cropX - 1, cropZ + 5, seed);
                placeFenceLine(cropX + 7, cropZ - 1, cropX + 7, cropZ + 5, seed);
            }
        }
    }


    // Asset v2 proporzionati: villaggio (pozzo/tenda/forno/props/gate/ponte)
    if (hasHut) {
        int ax=0,az=0,ab=0;
        if (findStructureSite(rng,6,10,BIOME_MEADOW,Vector2{(float)hutX,(float)hutZ},24.f,58.f,Vector2{(float)hutX,(float)hutZ},20.f,ax,az,ab)) placeWell(ax,az,ab,seed);
        if (findStructureSite(rng,8,10,BIOME_MEADOW,Vector2{(float)hutX,(float)hutZ},34.f,78.f,Vector2{(float)hutX,(float)hutZ},24.f,ax,az,ab)) placeTent(ax,az,ab,seed);
        if (findStructureSite(rng,5,10,BIOME_MEADOW,Vector2{(float)hutX,(float)hutZ},22.f,52.f,Vector2{(float)hutX,(float)hutZ},18.f,ax,az,ab)) placeOven(ax,az,ab,seed);
        if (findStructureSite(rng,7,8,BIOME_MEADOW,Vector2{(float)hutX,(float)hutZ},18.f,44.f,Vector2{(float)hutX,(float)hutZ},16.f,ax,az,ab)) placeSmallProps(ax,az,ab,seed);
        if (findStructureSite(rng,8,10,BIOME_MEADOW,Vector2{(float)hutX,(float)hutZ},42.f,90.f,Vector2{(float)hutX,(float)hutZ},30.f,ax,az,ab)) placeGate(ax,az,ab);
    }
    // Dungeon/forest: statua e arco; torce/lampioni sparsi su verde solido
    {
        int ax=0,az=0,ab=0;
        if (findStructureSite(rng,6,12,BIOME_FOREST,Vector2{0,0},-1.f,0.f,start,90.f,ax,az,ab)) placeStatue(ax,az,ab,seed);
        else if (findStructureSite(rng,6,12,BIOME_MEADOW,start,120.f,360.f,Vector2{-1e9f,-1e9f},0.f,ax,az,ab)) placeStatue(ax,az,ab,seed);
        if (findStructureSite(rng,10,12,BIOME_FOREST,Vector2{0,0},-1.f,0.f,start,120.f,ax,az,ab)) placeStoneArch(ax,az,ab,seed);
        else if (findStructureSite(rng,10,12,BIOME_PORTAL,gPortalSite,45.f,95.f,gPortalSite,36.f,ax,az,ab)) placeStoneArch(ax,az,ab,seed);
        for(int i=0;i<28;i++){
            int tx=(int)rng.range(50.f,(float)WORLD_X-50.f), tz=(int)rng.range(50.f,(float)WORLD_Z-50.f);
            size_t idx=mapIdx(tx,tz);
            if(shapeMask[idx]<.86f||pathMask[idx]>.015f||pathDistance[idx]<27.f||decoOccupancy[idx]) continue;
            if(terrainTopBlock(tx,tz)!=SLOPE) continue;
            placeTorchPost(tx,tz,heightMap[idx],(i%2)==0);
        }
    }

    // cartello vicino allo spawn e lanterne lungo il percorso
    placeSignpostNear(start, seed);
    placeRouteLanterns(seed, start);

    // 2) SANTUARIO DEL PORTALE e ALTARE DI CRISTALLO
    if (gPortalSiteOk) {
        int pSX = (int)gPortalSite.x, pSZ = (int)gPortalSite.y, minT = 0, maxT = 0;
        if (!greenSiteCheck(pSX, pSZ, 17, 22, minT, maxT)) {
            for (int dz = -18; dz <= 18; dz++) for (int dx = -18; dx <= 18; dx++) {
                int tx = pSX + dx, tz = pSZ + dz;
                if (tx >= 0 && tx < WORLD_X && tz >= 0 && tz < WORLD_Z) decoOccupancy[mapIdx(tx,tz)] = 0;
            }
        }
        if (greenSiteCheck(pSX, pSZ, 17, 22, minT, maxT)) placePortalShrine(pSX, pSZ, maxT, seed);
        int aX = 0, aZ = 0, aBase = 0;
        bool altarOk = findStructureSite(rng, 11, 22, BIOME_PORTAL, gPortalSite, 34.0f, 62.0f,
                                         gPortalSite, 30.0f, aX, aZ, aBase);
        if (!altarOk) altarOk = findStructureSite(rng, 11, 20, BIOME_MEADOW, start, 160.0f, 420.0f,
                                                gPortalSite, 120.0f, aX, aZ, aBase);
        if (altarOk) placeCrystalAltar(aX, aZ, aBase, seed);
    }

    // 3) CLUSTER ROVINE v3: 3 punti densi (foresta, poi meadow/portal)
    for (int r = 0; r < 8 && decoStats.ruinClusters < 3; r++) {
        int rX = 0, rZ = 0, rBase = 0;
        BiomeId want = (r % 3 == 2) ? BIOME_PORTAL : BIOME_FOREST;
        Vector2 nearP = (r % 3 == 2 && gPortalSiteOk) ? gPortalSite : Vector2{ 0, 0 };
        float nMin = (r % 3 == 2 && gPortalSiteOk) ? 55.0f : -1.0f;
        float nMax = (r % 3 == 2 && gPortalSiteOk) ? 110.0f : 0.0f;
        bool ok = findStructureSite(rng, 15, 16, want, nearP, nMin, nMax,
                                    start, 110.0f, rX, rZ, rBase);
        if (!ok) ok = findStructureSite(rng, 15, 14, BIOME_MEADOW, start, 140.0f, 420.0f,
                                        start, 120.0f, rX, rZ, rBase);
        if (ok) {
            bool far = true;
            for (const ClusterSpot& c : gRuinClusters)
                if (hypotf((float)rX - c.x, (float)rZ - c.z) < 130.0f) far = false;
            if (far) placeRuinCluster(rX, rZ, rBase, seed + (uint32_t)r * 101u, rng);
        }
    }

    // 4) MINE PROPS vicino agli ingressi delle grotte montuose
    for (const MountainCave& cave : mountainCaves) placeMineProps(cave, seed);

    // 5) LAGHI v3 (superficie piatta, profondita', schiuma, sabbia) e cascate
    for (int i = 0; i < 3; i++) {
        int wX = 0, wZ = 0, wBase = 0;
        BiomeId want = (i == 1) ? BIOME_MEADOW : BIOME_FOREST;
        bool lakeOk = findStructureSite(rng, 14, 7, want, Vector2{ 0, 0 }, -1.0f, 0.0f,
                              start, 70.0f, wX, wZ, wBase);
        int lakeR = (i == 2) ? 10 : 13;
        if (!lakeOk) { lakeOk = findStructureSite(rng, 11, 8, want, Vector2{ 0, 0 }, -1.0f, 0.0f,
                              start, 70.0f, wX, wZ, wBase); lakeR = 10; }
        if (lakeOk) placeWaterPool(wX, wZ, lakeR, seed + (uint32_t)i * 31u);
    }
    placeWaterfalls(seed);
    placeRiver(seed, rng); // fiume dal lago, ponti sopra dove serve
    // 5b) PONTI v3: solo attraversamenti veri acqua/void tra due sponde
    tryPlaceBridges(seed, rng);
    // 5c) AAA senza biomi: albero gigante, rovine uniche, isole, nuvole, pozzanghere
    {
        int ax=0,az=0,ab=0;
        if (findStructureSite(rng,16,18,BIOME_FOREST,Vector2{0,0},-1.f,0.f,start,150.f,ax,az,ab) ||
            findStructureSite(rng,16,18,BIOME_MEADOW,start,180.f,520.f,start,160.f,ax,az,ab))
            placeGiantTree(ax,az,ab,seed);
        const BiomeId ruinBiomes[4] = {BIOME_PORTAL, BIOME_FOREST, BIOME_CRYSTAL, BIOME_MEADOW};
        for (int i=0;i<4;i++) {
            if (findStructureSite(rng,13,16,ruinBiomes[i],Vector2{0,0},-1.f,0.f,start,170.f,ax,az,ab) ||
                findStructureSite(rng,13,16,BIOME_MEADOW,start,220.f,620.f,start,190.f,ax,az,ab))
                placeUniqueRuin(ax,az,ab,i,seed+(uint32_t)i*101u);
        }
        // isole fluttuanti sul bordo void
        int islands=0;
        for (int att=0; att<6000 && islands<5; att++) {
            int x=(int)rng.range(70.f,(float)WORLD_X-70.f), z=(int)rng.range(70.f,(float)WORLD_Z-70.f);
            if (shapeMask[mapIdx(x,z)] > 0.02f) continue;
            bool nearLand=false;
            for (int d=18; d<=46 && !nearLand; d+=7) {
                if (x-d>=0 && shapeMask[mapIdx(x-d,z)]>0.6f) nearLand=true;
                if (x+d<WORLD_X && shapeMask[mapIdx(x+d,z)]>0.6f) nearLand=true;
                if (z-d>=0 && shapeMask[mapIdx(x,z-d)]>0.6f) nearLand=true;
                if (z+d<WORLD_Z && shapeMask[mapIdx(x,z+d)]>0.6f) nearLand=true;
            }
            if (!nearLand) continue;
            placeFloatingIsland(x,z,86+(int)rng.range(0,22),seed+(uint32_t)islands*31u);
            islands++;
        }
        printf("AAA_ISLANDS %d giant=%d\n", islands, gGiantTreeOk?1:0); fflush(stdout);
        placeSurfaceClouds(seed, start);
        placePuddles(seed, rng);
    }

    // 6) DETTAGLI NELLE GROTTE (lava, stalagmiti, cristalli, funghi)
    for (const MountainCave& cave : mountainCaves) placeCaveDetails(cave, seed);

    // 6b) CLUSTER VEGETAZIONE ALTA FITTISSIMA v3
    placeDenseVegetationClusters(seed, start, rng);
    placeBiomeDungeonEntrances(seed, start);
    // 7) DECORAZIONI SPARSE: alberi, cespugli, erba, fiori, rocce, cristalli, viti
    scatterNature(seed, start, rng);
    generateScatter(seed);
    generateSmallProps(seed);
    if (gHutSpotOk) { gDetailVillageSpot = gHutSpot; gDetailVillageSpotOk = true; }
}

// ----------------------------------------------------------------------------
// Validazione BFS e report di generazione
// ----------------------------------------------------------------------------

// Statistiche di raggiungibilita' e percentuali delle zone
struct ReachStats {
    float redPct = 0.0f, greenPct = 0.0f, yellowPct = 0.0f;
    float redReachPct = 0.0f, greenReachPct = 0.0f, greenReachVsBaselinePct = 0.0f;
    int redCells = 0, greenCells = 0, yellowCells = 0, landCells = 0;
    int blockedRemoved = 0;
};
static ReachStats gReachStats;
static float gGenMs = 0.0f; // tempo di generazione dell'ultima mappa (ms)

// BFS di raggiungibilita' dallo spawn con le stesse regole del player:
// gradino massimo PLAYER_MAX_STEP_UP verso l'alto, giallo (PEAK) vietato.
static void computeReachability(Vector2 start, bool useDecoBlocked, std::vector<uint8_t>& visited) {
    visited.assign((size_t)WORLD_X * WORLD_Z, 0);
    std::vector<int> queue;
    queue.reserve(200000);
    int sx = std::clamp((int)start.x, 1, WORLD_X - 2);
    int sz = std::clamp((int)start.y, 1, WORLD_Z - 2);
    // True se la colonna e' calpestabile (terra, non gialla, non bloccata)
    auto passable = [&](int x, int z) -> bool {
        size_t idx = mapIdx(x, z);
        if (shapeMask[idx] <= 0.02f) return false;
        int h = heightMap[idx];
        if (h <= 0) return false;
        if (gridData[gridIdx(x, h, z)] == PEAK) return false;
        if (useDecoBlocked && decoBlocked[idx]) return false;
        return true;
    };
    if (!passable(sx, sz)) return;
    visited[mapIdx(sx, sz)] = 1;
    queue.push_back(sx * WORLD_Z + sz);
    static const int dxs[4] = { 1, -1, 0, 0 };
    static const int dzs[4] = { 0, 0, 1, -1 };
    size_t head = 0;
    while (head < queue.size()) {
        int code = queue[head++];
        int x = code / WORLD_Z, z = code % WORLD_Z;
        int h = heightMap[mapIdx(x, z)];
        for (int d = 0; d < 4; d++) {
            int nx = x + dxs[d], nz = z + dzs[d];
            if (nx < 1 || nx >= WORLD_X - 1 || nz < 1 || nz >= WORLD_Z - 1) continue;
            size_t nIdx = mapIdx(nx, nz);
            if (visited[nIdx] || !passable(nx, nz)) continue;
            if (heightMap[nIdx] - h > PLAYER_MAX_STEP_UP) continue; // salita troppo ripida
            visited[nIdx] = 1;
            queue.push_back(nx * WORLD_Z + nz);
        }
    }
}

// Convalida le decorazioni: calcola percentuali delle zone, BFS prima e dopo
// le decorazioni. Se una decorazione blocca il verde, la rimuove e ripete.
static void validateDecorations(Vector2 start) {
    gReachStats = ReachStats{};
    for (int x = 0; x < WORLD_X; x++) {
        for (int z = 0; z < WORLD_Z; z++) {
            size_t idx = mapIdx(x, z);
            if (shapeMask[idx] <= 0.02f) continue;
            int h = heightMap[idx];
            if (h <= 0) continue;
            uint8_t top = gridData[gridIdx(x, h, z)];
            gReachStats.landCells++;
            if (top == PEAK) gReachStats.yellowCells++;
            else if (top == SLOPE) gReachStats.greenCells++;
            else if (top == PLAIN && pathMask[idx] > 0.52f) gReachStats.redCells++;
        }
    }
    std::vector<uint8_t> baseline, after;
    computeReachability(start, false, baseline); // prima delle decorazioni (blocchi ignorati)
    computeReachability(start, true, after);     // con i blocchi delle decorazioni
    int redTotal = 0, redReach = 0, greenTotal = 0, greenReach = 0, greenBase = 0;
    // Conta rosso/verde raggiungibili: le celle con decorazione bloccante non
    // contano come verde calpestabile. Se il verde scende sotto il 95% di quello
    // raggiungibile prima delle decorazioni, rimuovo i blocchi responsabili.
    for (int iter = 0; iter < 3; iter++) {
        redTotal = redReach = greenTotal = greenReach = greenBase = 0;
        for (int x = 0; x < WORLD_X; x++) {
            for (int z = 0; z < WORLD_Z; z++) {
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] <= 0.02f) continue;
                int h = heightMap[idx];
                if (h <= 0) continue;
                uint8_t top = gridData[gridIdx(x, h, z)];
                if (top == SLOPE) {
                    if (!decoBlocked[idx]) {
                        greenTotal++;
                        if (after[idx]) greenReach++;
                    }
                    if (baseline[idx]) greenBase++;
                } else if (top == PLAIN && pathMask[idx] > 0.52f) {
                    redTotal++;
                    if (after[idx]) redReach++;
                }
            }
        }
        if (greenBase == 0 || (float)greenReach >= 0.95f * (float)greenBase) break;
        // Rimuove i blocchi entro 3 celle dal verde raggiungibile prima ma non dopo
        int removed = 0;
        for (int x = 1; x < WORLD_X - 1; x++) {
            for (int z = 1; z < WORLD_Z - 1; z++) {
                size_t idx = mapIdx(x, z);
                if (!baseline[idx] || after[idx] || decoBlocked[idx]) continue;
                for (int dz = -3; dz <= 3; dz++) for (int dx = -3; dx <= 3; dx++) {
                    int nx = x + dx, nz = z + dz;
                    if (nx < 0 || nx >= WORLD_X || nz < 0 || nz >= WORLD_Z) continue;
                    size_t nIdx = mapIdx(nx, nz);
                    if (decoBlocked[nIdx]) { decoBlocked[nIdx] = 0; decoOccupancy[nIdx] = 0; removed++; }
                }
            }
        }
        gReachStats.blockedRemoved += removed;
        if (removed == 0) break;
        computeReachability(start, true, after);
    }
    float land = (float)std::max(1, gReachStats.landCells);
    gReachStats.redPct = 100.0f * (float)gReachStats.redCells / land;
    gReachStats.greenPct = 100.0f * (float)gReachStats.greenCells / land;
    gReachStats.yellowPct = 100.0f * (float)gReachStats.yellowCells / land;
    gReachStats.redReachPct = (redTotal > 0) ? 100.0f * (float)redReach / (float)redTotal : 100.0f;
    gReachStats.greenReachPct = (greenTotal > 0) ? 100.0f * (float)greenReach / (float)greenTotal : 100.0f;
    gReachStats.greenReachVsBaselinePct = (greenBase > 0) ? 100.0f * (float)greenReach / (float)greenBase : 100.0f;
}

// Scrive il report di generazione su stdout e in coda a world_report.txt
static void writeWorldReport(uint32_t seed) {
    FILE* f = fopen("world_report.txt", "a");
    auto emit = [&](const char* fmt, ...) {
        va_list args;
        va_start(args, fmt);
        vprintf(fmt, args);
        va_end(args);
        if (f) {
            va_start(args, fmt);
            vfprintf(f, fmt, args);
            va_end(args);
        }
    };
    emit("=== REPORT MONDO VOXEL ===\n");
    emit("seed: %u\n", seed);
    emit("tempo generazione: %.0f ms\n", gGenMs);
    emit("terra giocabile: %d celle\n", gReachStats.landCells);
    emit("rosso: %.1f%%  verde: %.1f%%  giallo: %.1f%%\n", gReachStats.redPct, gReachStats.greenPct, gReachStats.yellowPct);
    emit("rosso raggiungibile: %.1f%%\n", gReachStats.redReachPct);
    emit("verde raggiungibile: %.1f%% (prima delle decorazioni: %.1f%%)\n", gReachStats.greenReachPct, gReachStats.greenReachVsBaselinePct);
    emit("blocchi decorativi rimossi dalla convalida: %d\n", gReachStats.blockedRemoved);
    emit("alberi: %d (querce %d, pini %d, rosa %d)\n", decoStats.trees, decoStats.oaks, decoStats.pines, decoStats.pinkTrees);
    emit("cespugli: %d  ciuffi d'erba: %d  fiori: %d  rampicanti: %d  funghi: %d\n", decoStats.bushes, decoStats.grassTufts, decoStats.flowers, decoStats.vines, decoStats.mushrooms);
    emit("rocce: %d (massi %d)  cristalli: %d  stalagmiti: %d\n", decoStats.rocks, decoStats.boulders, decoStats.crystals, decoStats.stalagmites);
    emit("lanterne: %d  cartelli: %d  recinti: %d  casse: %d  coltivazioni: %d\n", decoStats.lanterns, decoStats.signposts, decoStats.fences, decoStats.crates, decoStats.crops);
    emit("landmark: %d (capanne %d, bancarelle %d, portali %d, altari %d, rovine %d, miniere %d)\n", decoStats.landmarks, decoStats.huts, decoStats.stalls, decoStats.portals, decoStats.altars, decoStats.ruins, decoStats.mines);
    emit("acqua: %d laghi, %d cascate, ponti veri: %d, cluster vegetazione: %d, cluster rovine: %d\n", decoStats.waterPools, decoStats.waterfalls, decoStats.bridges, decoStats.vegClusters, decoStats.ruinClusters);
    emit("voxel decorativi statici: %d / %d\n", decoStats.voxels, MAX_STATIC_DECORATION_VOXELS);
    emit("prop piccoli 1/8 contestuali: %d (budget %d), scatter 1/8: %d, ancore dettaglio: %d\n", decoStats.smallProps18, MAX_SMALL_PROP_INSTANCES, (int)gScatter.size(), (int)gDetailAnchors.size());
    emit("luci finte: %d (max %d nello shader)  particelle max: %d\n", (int)lightSources.size(), MAX_FAKE_LIGHTS, MAX_PARTICLES);
    { long bc[4]={0}; for (uint8_t b: biomeMap) if (b<4) bc[b]++;
      emit("zone superficie celle: meadow=%ld forest=%ld crystal=%ld portal=%ld\n", bc[0],bc[1],bc[2],bc[3]); }
    emit("ingressi dungeon istanziati: %d\n", (int)gDungeonEntrances.size());
    for (int k=0;k<4;k++){int n=0;for(auto&e:gDungeonEntrances)if(e.kind==k)n++;
        emit("ingresso dungeon %s: %d\n", dungeonKindName(k), n);}
    emit("\n");
    if (f) fclose(f);
}

// ----------------------------------------------------------------------------
// FASE G: VFX voxel con pool limitato (nessuna allocazione per frame)
// ----------------------------------------------------------------------------

// Particella dinamica: piccolo cubo non allineato alla griglia del terreno
struct Particle {
    Vector3 pos, vel; Color color; float size; float life, maxLife, alpha;
    uint8_t kind; bool active; float seed;
};
static Particle gParticles[MAX_PARTICLES]; // pool fisso, max 800 attive
static int gParticleCursor = 0;
static float gFrameMsAvg = 16.0f; // budget particelle adattivo
static bool gVfxInDungeon = false; // ambiente superficie vs dungeon
static int gVfxDungeonKind = 0;    // tipo dungeon per palette particelle ambiente
static Rng gVfxRng = { 1u };               // generatore deterministico VFX
static float gAmbientTimer = 0.0f;         // accumulatore spawn ambientale
static float gParticleScale = 1.0f;        // setting utente (menu pausa)
static float gAutoQuality = 1.0f;          // Night18: scala particelle adattiva FPS
static std::vector<LightSource> gDunLights; // Night35: emettitori particelle dungeon

// Prepara il pool: tutte le particelle spente
static void initParticleSystem(uint32_t seed) {
    for (int i = 0; i < MAX_PARTICLES; i++) { gParticles[i].active = false; gParticles[i].life = 0.0f; }
    gParticleCursor = 0;
    gAmbientTimer = 0.0f;
    gVfxRng.s = seed ? (seed ^ 0x9a71c1u) : 7u;
}

// Occupa il primo slot libero trovato dal cursore e inizializza la particella
static bool spawnParticle(uint8_t kind, Vector3 pos, Vector3 vel, Color color, float size, float life) {
    if (!ENABLE_VFX) return false;
    // Budget adattivo: a FPS bassi taglia ambiente, mai burst combattimento
    bool ambient=(kind==PART_FIREFLY||kind==PART_LEAF||kind==PART_DUST||kind==PART_RAIN||kind==PART_SNOW);
    if(ambient&&gFrameMsAvg>34.0f&&(gVfxRng.f()<0.65f)) return false;
    if(ambient&&gFrameMsAvg>22.0f&&(gVfxRng.f()<0.35f)) return false;
    for (int tries = 0; tries < 8; tries++) {
        int i = gParticleCursor;
        gParticleCursor = (gParticleCursor + 1) % MAX_PARTICLES;
        if (gParticles[i].active) continue;
        Particle& p = gParticles[i];
        p.active = true; p.kind = kind; p.pos = pos; p.vel = vel; p.color = color;
        p.size = size; p.life = life; p.maxLife = life; p.alpha = 1.0f;
        p.seed = gVfxRng.f() * 100.0f;
        return true;
    }
    return false;
}

// --- Game feel notte: burst, numeri danno, hitstop, shake (Minecraft Dungeons) ---
static float gHitStop = 0.0f;   // secondi di quasi-freeze sugli impatti
static float gShake = 0.0f;
struct DmgNum { Vector3 pos; int value; float life; bool crit; bool active; };
static DmgNum gDmgNums[48] = {};
static void spawnDamageNumber(Vector3 pos, float dmg, bool crit){
    for(auto& d: gDmgNums) if(!d.active){ d.pos={pos.x,pos.y+0.16f,pos.z}; d.value=(int)std::max(1.0f,dmg);
        d.life=0.85f; d.crit=crit; d.active=true; return; }
}
static void burstParticles(Vector3 pos, Color color, int count, float speed, float size, float life, uint8_t kind=PART_BURST){
    count=std::max(1,(int)(count*gParticleScale*gAutoQuality));
    for(int i=0;i<count;i++){ float a=gVfxRng.range(0,6.2831853f), up=gVfxRng.range(0.2f,1.0f);
        Vector3 v={cosf(a)*speed*gVfxRng.range(0.3f,1.0f), up*speed*0.9f, sinf(a)*speed*gVfxRng.range(0.3f,1.0f)};
        spawnParticle(kind,{pos.x+gVfxRng.range(-0.02f,0.02f),pos.y+gVfxRng.range(0,0.06f),pos.z+gVfxRng.range(-0.02f,0.02f)},
                      v,color,size*gVfxRng.range(0.7f,1.5f),life*gVfxRng.range(0.6f,1.2f)); }
}
static void ringParticles(Vector3 pos, Color color, int count, float radius, float size){
    count=std::max(4,(int)(count*gParticleScale*gAutoQuality));
    for(int i=0;i<count;i++){ float a=6.2831853f*i/count;
        spawnParticle(PART_TRAIL,{pos.x+cosf(a)*radius,pos.y+0.02f,pos.z+sinf(a)*radius},
                      {cosf(a)*0.22f,0.05f,sinf(a)*0.22f},color,size,0.55f); }
}

// Aggiorna le particelle attive e genera quelle nuove da emettitori e ambiente
static void updateParticles(float dt, Vector3 playerPos, uint8_t playerBiome, bool onPath, bool moving) {
    float time = (float)GetTime();
    for(auto& d: gDmgNums) if(d.active){ d.life-=dt; d.pos.y+=0.22f*dt; if(d.life<=0)d.active=false; }
    // Meteo denso: pioggia/neve/polline attorno al player (tante particelle)
    if(!gVfxInDungeon&&gEnv.weather==1) for(int i=0;i<7;i++)
        spawnParticle(PART_RAIN,{playerPos.x+gVfxRng.range(-2.4f,2.4f),playerPos.y+gVfxRng.range(0.8f,1.6f),playerPos.z+gVfxRng.range(-2.4f,2.4f)},
                      {0,0,0},Color{150,190,240,255},0.008f,gVfxRng.range(0.5f,0.9f));
    if(!gVfxInDungeon&&gEnv.weather==2) for(int i=0;i<4;i++)
        spawnParticle(PART_SNOW,{playerPos.x+gVfxRng.range(-2.2f,2.2f),playerPos.y+gVfxRng.range(0.7f,1.5f),playerPos.z+gVfxRng.range(-2.2f,2.2f)},
                      {0,0,0},Color{245,248,255,255},0.010f,gVfxRng.range(2.0f,3.6f));
    float maxD2 = 26.0f * 26.0f;
    for (int i = 0; i < MAX_PARTICLES; i++) {
        Particle& p = gParticles[i];
        if (!p.active) continue;
        p.life -= dt;
        float dx = p.pos.x - playerPos.x, dz = p.pos.z - playerPos.z;
        if (p.life <= 0.0f || dx * dx + dz * dz > maxD2) { p.active = false; continue; }
        float fade = std::clamp(p.life / std::max(0.01f, p.maxLife), 0.0f, 1.0f);
        switch (p.kind) {
            case PART_FIREFLY: // lucciola: deriva lenta e ondeggia, pulsa
                p.pos.x += (p.vel.x + sinf(time * 1.3f + p.seed) * 0.05f) * dt;
                p.pos.y += (p.vel.y + sinf(time * 2.1f + p.seed * 2.0f) * 0.04f) * dt;
                p.pos.z += (p.vel.z + cosf(time * 1.1f + p.seed) * 0.05f) * dt;
                p.alpha = (0.45f + 0.55f * fabsf(sinf(time * 2.6f + p.seed))) * fade;
                break;
            case PART_LEAF: // foglia che cade ondeggiando
                p.pos.y -= 0.16f * dt; p.pos.x += cosf(gEnv.windAngle) * 0.05f * gEnv.windStrength * dt; p.pos.z += sinf(gEnv.windAngle) * 0.05f * gEnv.windStrength * dt;
                p.pos.x += sinf(time * 2.2f + p.seed) * 0.22f * dt;
                p.pos.z += cosf(time * 1.8f + p.seed) * 0.18f * dt;
                p.alpha = fade;
                break;
            case PART_DUST: // polvere sul percorso
                p.pos.x += p.vel.x * dt; p.pos.y += p.vel.y * dt; p.pos.z += p.vel.z * dt;
                p.alpha = 0.55f * fade;
                break;
            case PART_SMOKE: // fumo del camino: sale e si allarga
                p.pos.y += 0.42f * dt;
                p.pos.x += (p.vel.x + sinf(time * 0.9f + p.seed) * 0.08f) * dt;
                p.pos.z += (p.vel.z + cosf(time * 0.8f + p.seed) * 0.08f) * dt;
                p.size += 0.012f * dt;
                p.alpha = 0.55f * fade;
                break;
            case PART_SPARK: // scintilla di cristallo: sale e svanisce
                p.pos.x += p.vel.x * dt; p.pos.y += p.vel.y * dt; p.pos.z += p.vel.z * dt;
                p.alpha = fade;
                break;
            case PART_PORTAL: // particella viola: sale e orbita attorno al portale
                p.pos.y += p.vel.y * dt;
                p.pos.x += sinf(time * 1.7f + p.seed) * 0.18f * dt;
                p.pos.z += cosf(time * 1.5f + p.seed) * 0.18f * dt;
                p.alpha = fade;
                break;
            case PART_EMBER: // brace sopra la lava
                p.pos.y += p.vel.y * dt;
                p.pos.x += sinf(time * 3.0f + p.seed) * 0.10f * dt;
                p.pos.z += p.vel.z * dt;
                p.alpha = fade;
                break;
            case PART_BURST: // frammento voxel da impatto: gravita' + attrito
                p.vel.y -= 3.2f * dt; p.vel.x *= (1.0f-2.2f*dt); p.vel.z *= (1.0f-2.2f*dt);
                p.pos.x += p.vel.x*dt; p.pos.y += p.vel.y*dt; p.pos.z += p.vel.z*dt;
                p.alpha = fade; break;
            case PART_TRAIL: // scia/onda: si espande e svanisce
                p.pos.x += p.vel.x*dt; p.pos.y += p.vel.y*dt; p.pos.z += p.vel.z*dt;
                p.size += 0.02f*dt; p.alpha = 0.85f*fade; break;
            case PART_HEAL: case PART_LOOT: // sale a spirale
                p.pos.y += 0.30f*dt; p.pos.x += sinf(time*4.0f+p.seed)*0.12f*dt; p.pos.z += cosf(time*4.0f+p.seed)*0.12f*dt;
                p.alpha = fade; break;
            case PART_RAIN: // pioggia veloce inclinata dal vento
                p.pos.y -= 2.6f*dt; p.pos.x += cosf(gEnv.windAngle)*0.35f*dt; p.pos.z += sinf(gEnv.windAngle)*0.35f*dt;
                p.alpha = 0.75f*fade; break;
            case PART_RUNE: // runa ancestrale: orbita stretta salendo, pulsa
                p.pos.y += 0.20f*dt;
                p.pos.x += sinf(time*5.2f+p.seed)*0.30f*dt;
                p.pos.z += cosf(time*5.2f+p.seed)*0.30f*dt;
                p.size += sinf(time*7.0f+p.seed)*0.006f*dt;
                p.alpha = fade; break;
            case PART_SNOW: // neve lenta ondeggiata
                p.pos.y -= 0.28f*dt; p.pos.x += sinf(time*1.6f+p.seed)*0.14f*dt + cosf(gEnv.windAngle)*0.08f*dt;
                p.pos.z += cosf(time*1.3f+p.seed)*0.12f*dt; p.alpha = 0.95f*fade; break;
            default: // PART_SPLASH: goccia che cade
                p.vel.y -= 5.0f * dt;
                p.pos.x += p.vel.x * dt; p.pos.y += p.vel.y * dt; p.pos.z += p.vel.z * dt;
                p.alpha = 0.8f * fade;
                break;
        }
    }
    if (!ENABLE_VFX) return;
    if(gVfxInDungeon){ // polvere/s scintille dungeon attorno al player
        if(gVfxRng.f()<dt*14.0f) spawnParticle(PART_DUST,
            {playerPos.x+gVfxRng.range(-0.7f,0.7f),playerPos.y+gVfxRng.range(0.02f,0.30f),playerPos.z+gVfxRng.range(-0.7f,0.7f)},
            {0,0.015f,0},Color{220,205,180,255},0.007f,gVfxRng.range(1.2f,2.4f));
        if(gVfxRng.f()<dt*5.0f) spawnParticle(PART_SPARK,
            {playerPos.x+gVfxRng.range(-0.6f,0.6f),playerPos.y+gVfxRng.range(0.05f,0.28f),playerPos.z+gVfxRng.range(-0.6f,0.6f)},
            {0,0.05f,0},Color{186,150,255,255},0.008f,gVfxRng.range(0.8f,1.6f));
        // Night 23: firma ambiente per tipo dungeon (spore/braci/motes/sabbia)
        if(gVfxRng.f()<dt*9.0f){
            Vector3 pp{playerPos.x+gVfxRng.range(-0.9f,0.9f),playerPos.y+gVfxRng.range(0.04f,0.42f),playerPos.z+gVfxRng.range(-0.9f,0.9f)};
            switch(gVfxDungeonKind){
                case 1: spawnParticle(PART_FIREFLY,pp,{0,0.02f,0},Color{170,240,150,255},0.009f,gVfxRng.range(1.6f,3.0f)); break;
                case 2: spawnParticle(PART_EMBER,pp,{0,0.10f,0},Color{255,150,60,255},0.008f,gVfxRng.range(1.0f,2.0f)); break;
                case 3: spawnParticle(PART_RUNE,pp,{0,0.03f,0},Color{190,140,255,255},0.010f,gVfxRng.range(1.4f,2.6f)); break;
                case 4: spawnParticle(PART_DUST,pp,{0.05f,-0.01f,0},Color{240,205,130,255},0.007f,gVfxRng.range(1.2f,2.2f)); break;
                default: spawnParticle(PART_SPARK,pp,{0,0.04f,0},Color{130,236,240,255},0.008f,gVfxRng.range(1.0f,2.0f)); break;
            }
        }
        // Night 35: emettitori veri sulle luci dungeon vicine (lanterne,
        // cristalli, altare, lava): braci/scintille/rune dal punto luce,
        // non solo attorno al player. Camere grandi = dettaglio ovunque.
        for(const LightSource& li : gDunLights){
            float dx=li.pos.x-playerPos.x, dz=li.pos.z-playerPos.z;
            if(dx*dx+dz*dz>2.6f*2.6f) continue;
            if(gVfxRng.f()>dt*2.2f*gParticleScale*gAutoQuality) continue;
            Vector3 pp{li.pos.x+gVfxRng.range(-0.05f,0.05f),
                       li.pos.y+gVfxRng.range(-0.04f,0.05f),
                       li.pos.z+gVfxRng.range(-0.05f,0.05f)};
            uint8_t pk = li.kind==LIGHT_LANTERN||li.kind==LIGHT_LAVA ? PART_EMBER
                       : li.kind==LIGHT_ALTAR||li.kind==LIGHT_PORTAL ? PART_RUNE
                       : PART_SPARK;
            spawnParticle(pk,pp,{gVfxRng.range(-0.02f,0.02f),gVfxRng.range(0.05f,0.14f),
                                 gVfxRng.range(-0.02f,0.02f)},
                          li.color,0.009f,gVfxRng.range(0.9f,1.9f));
        }
        return; }
    // Emettitori statici vicini al player (camino, cristalli, portale, lava, acqua)
    for (const StaticEmitter& em : staticEmitters) {
        float dx = em.pos.x - playerPos.x, dz = em.pos.z - playerPos.z;
        if (dx * dx + dz * dz > 14.0f * 14.0f) continue;
        if (gVfxRng.f() > dt * 1.4f) continue; // probabilita' proporzionale a dt
        Vector3 ppos = em.pos;
        if (em.kind == PART_SMOKE) {
            spawnParticle(PART_SMOKE, ppos, Vector3{ gVfxRng.range(-0.08f, 0.08f), 0.0f, gVfxRng.range(-0.08f, 0.08f) },
                          Color{ 200, 200, 206, 255 }, 0.045f, gVfxRng.range(2.6f, 4.0f));
        } else if (em.kind == PART_PORTAL) {
            ppos.x += gVfxRng.range(-0.06f, 0.06f); ppos.y += gVfxRng.range(-0.10f, 0.10f); ppos.z += gVfxRng.range(-0.05f, 0.05f);
            spawnParticle(PART_PORTAL, ppos, Vector3{ 0.0f, gVfxRng.range(0.10f, 0.26f), 0.0f },
                          Color{ 176, 100, 255, 255 }, 0.014f, gVfxRng.range(1.6f, 2.8f));
        } else if (em.kind == PART_EMBER) {
            ppos.x += gVfxRng.range(-0.15f, 0.15f); ppos.z += gVfxRng.range(-0.15f, 0.15f);
            spawnParticle(PART_EMBER, ppos, Vector3{ 0.0f, gVfxRng.range(0.16f, 0.34f), 0.0f },
                          Color{ 255, 130, 44, 255 }, 0.011f, gVfxRng.range(1.4f, 2.6f));
        } else if (em.kind == PART_SPLASH) {
            float a = gVfxRng.range(0.0f, 6.2831853f), r = gVfxRng.range(0.0f, em.radius);
            ppos.x += cosf(a) * r; ppos.z += sinf(a) * r; ppos.y -= 0.06f;
            spawnParticle(PART_SPLASH, ppos, Vector3{ 0.0f, gVfxRng.range(0.25f, 0.6f), 0.0f },
                          Color{ 150, 208, 240, 255 }, 0.013f, gVfxRng.range(0.7f, 1.3f));
        } else { // PART_SPARK
            ppos.x += gVfxRng.range(-0.08f, 0.08f); ppos.y += gVfxRng.range(-0.08f, 0.08f); ppos.z += gVfxRng.range(-0.08f, 0.08f);
            spawnParticle(PART_SPARK, ppos, Vector3{ gVfxRng.range(-0.06f, 0.06f), gVfxRng.range(0.08f, 0.20f), gVfxRng.range(-0.06f, 0.06f) },
                          (gVfxRng.f() < 0.5f) ? Color{ 130, 236, 240, 255 } : Color{ 186, 130, 255, 255 }, 0.011f, gVfxRng.range(0.8f, 1.8f));
        }
    }
    // Spawn ambientale cadenzato (0.08 s): lucciole, foglie, polvere
    gAmbientTimer += dt;
    if (gAmbientTimer < 0.045f) return;
    gAmbientTimer = 0.0f;
    if ((playerBiome == BIOME_MEADOW || playerBiome == BIOME_FOREST || playerBiome == BIOME_PORTAL) && gVfxRng.f() < 0.75f) {
        float a = gVfxRng.range(0.0f, 6.2831853f), r = gVfxRng.range(0.8f, 2.6f);
        Vector3 p = { playerPos.x + cosf(a) * r, playerPos.y + gVfxRng.range(0.18f, 0.9f), playerPos.z + sinf(a) * r };
        spawnParticle(PART_FIREFLY, p, Vector3{ gVfxRng.range(-0.08f, 0.08f), gVfxRng.range(0.02f, 0.08f), gVfxRng.range(-0.08f, 0.08f) },
                      Color{ 228, 240, 140, 255 }, 0.010f, gVfxRng.range(2.4f, 4.6f));
    }
    // foglie che cadono: solo vicino agli alberi piu' vicini al player
    for (const TreeSpot& ts : treeSpots) {
        float tx = (ts.pos.x + 0.5f) * CUBE_SIZE, tz = (ts.pos.y + 0.5f) * CUBE_SIZE;
        float dx = tx - playerPos.x, dz = tz - playerPos.z;
        if (dx * dx + dz * dz > 3.2f * 3.2f) continue;
        if (gVfxRng.f() < 0.30f) {
            Vector3 p = { tx + gVfxRng.range(-0.16f, 0.16f), (float)(ts.topY + 16) * CUBE_SIZE, tz + gVfxRng.range(-0.16f, 0.16f) };
            Color lc = (ts.kind == 2) ? Color{ 240, 160, 190, 255 } : ((ts.kind == 1) ? Color{ 60, 120, 56, 255 } : Color{ 110, 170, 74, 255 });
            spawnParticle(PART_LEAF, p, Vector3{ 0.0f, 0.0f, 0.0f }, lc, 0.011f, gVfxRng.range(2.0f, 3.4f));
            break;
        }
    }
    // polvere leggera sul percorso quando il player si muove
    if (onPath && moving && gVfxRng.f() < 0.55f) {
        Vector3 p = { playerPos.x + gVfxRng.range(-0.05f, 0.05f), playerPos.y + 0.01f, playerPos.z + gVfxRng.range(-0.05f, 0.05f) };
        spawnParticle(PART_DUST, p, Vector3{ gVfxRng.range(-0.04f, 0.04f), gVfxRng.range(0.04f, 0.10f), gVfxRng.range(-0.04f, 0.04f) },
                      Color{ 206, 190, 160, 255 }, 0.010f, gVfxRng.range(0.6f, 1.2f));
    }
}

// Disegna le particelle come piccoli quadrati voxel in sovraimpressione 2D:
// proietta la posizione 3D sullo schermo e disegna un quadratino con la dimensione
// apparente della particella, con un piccolo riflesso chiaro per l'effetto cubetto.
// Semplice e sicuro: nessuna mesh, nessun buffer, nessuno stato GL da gestire.
static void drawParticles(Vector3 playerPos, Camera3D camera) {
    if (!ENABLE_VFX) return;
    // Night 36: una sola proiezione per particella (lato stimato da
    // distanza camera + fovy), tempo e schermo fuori dal loop.
    const float tNow = (float)GetTime();
    const float scrW = (float)GetScreenWidth(), scrH = (float)GetScreenHeight();
    const float sideK = scrH / (2.0f * tanf(camera.fovy * 0.5f * 0.0174533f));
    for (int i = 0; i < MAX_PARTICLES; i++) {
        const Particle& p = gParticles[i];
        if (!p.active) continue;
        float dx = p.pos.x - playerPos.x, dz = p.pos.z - playerPos.z;
        if (dx * dx + dz * dz > 6.0f * 6.0f) continue; // oltre la vista utile
        Vector2 sc = GetWorldToScreen(p.pos, camera);
        float cdx = p.pos.x - camera.position.x;
        float cdy = p.pos.y - camera.position.y;
        float cdz = p.pos.z - camera.position.z;
        float camDist = sqrtf(cdx*cdx + cdy*cdy + cdz*cdz);
        float side = sideK * p.size / std::max(0.05f, camDist); // lato in pixel
        if (side < 1.6f) side = 1.6f;    // minimo visibile
        if (side > 30.0f) side = 30.0f;  // massimo: mai un blocco gigante
        // Salta le particelle proiettate fuori schermo (dietro la camera o ai bordi)
        if (sc.x < -70.0f || sc.x > scrW + 70.0f ||
            sc.y < -70.0f || sc.y > scrH + 70.0f) continue;
        float a = std::clamp(p.alpha, 0.0f, 1.0f);
        unsigned char alpha = (unsigned char)(255.0f * a);
        if (alpha < 12) continue;
        Color base = { p.color.r, p.color.g, p.color.b, alpha };
        Color light = { (unsigned char)(p.color.r + (255 - p.color.r) * 0.35f),
                        (unsigned char)(p.color.g + (255 - p.color.g) * 0.35f),
                        (unsigned char)(p.color.b + (255 - p.color.b) * 0.35f), alpha };
        float x = sc.x - side * 0.5f, y = sc.y - side * 0.5f;
        // Night 27: forma per tipo, non solo quadratini (dettaglio Minecraft Dungeons)
        float t = tNow;
        if (p.kind == PART_RAIN) { // striscia verticale inclinata dal vento
            float lean = cosf(gEnv.windAngle) * side * 1.6f;
            DrawLineEx(Vector2{ sc.x - lean, sc.y - side * 2.2f }, Vector2{ sc.x + lean, sc.y + side * 2.2f },
                       std::max(1.0f, side * 0.28f), base);
            continue;
        }
        if (p.kind == PART_RUNE || p.kind == PART_PORTAL) { // rombo runico rotante
            float rot = t * 90.0f + p.seed * 7.0f;
            DrawRectanglePro(Rectangle{ sc.x, sc.y, side * 1.15f, side * 1.15f },
                             Vector2{ side * 0.575f, side * 0.575f }, rot, base);
            float core = std::max(1.0f, side * 0.34f);
            DrawRectangleRec(Rectangle{ sc.x - core * 0.5f, sc.y - core * 0.5f, core, core }, light);
            continue;
        }
        if (p.kind == PART_LEAF) { // foglia ruotata che ondeggia
            float rot = sinf(t * 2.4f + p.seed) * 55.0f;
            DrawRectanglePro(Rectangle{ sc.x, sc.y, side * 1.5f, side * 0.72f },
                             Vector2{ side * 0.75f, side * 0.36f }, rot, base);
            continue;
        }
        if (p.kind == PART_SPARK || p.kind == PART_FIREFLY || p.kind == PART_EMBER) { // scintilla a croce con nucleo
            float arm = side * 1.7f, th = std::max(1.0f, side * 0.30f);
            DrawRectangleRec(Rectangle{ sc.x - arm * 0.5f, sc.y - th * 0.5f, arm, th }, base);
            DrawRectangleRec(Rectangle{ sc.x - th * 0.5f, sc.y - arm * 0.5f, th, arm }, base);
            DrawRectangleRec(Rectangle{ x, y, side, side }, light);
            continue;
        }
        if (p.kind == PART_HEAL) { // croce cura
            float arm = side * 1.9f, th = std::max(1.4f, side * 0.42f);
            DrawRectangleRec(Rectangle{ sc.x - arm * 0.5f, sc.y - th * 0.5f, arm, th }, base);
            DrawRectangleRec(Rectangle{ sc.x - th * 0.5f, sc.y - arm * 0.5f, th, arm }, base);
            continue;
        }
        if (p.kind == PART_SMOKE || p.kind == PART_DUST) { // sbuffo morbido a due strati
            float big = side * 1.8f;
            Color soft = base; soft.a = (unsigned char)(alpha * 0.45f);
            DrawRectangleRec(Rectangle{ sc.x - big * 0.5f, sc.y - big * 0.5f, big, big }, soft);
            DrawRectangleRec(Rectangle{ x, y, side, side }, base);
            continue;
        }
        DrawRectangleRec(Rectangle{ x, y, side, side }, base);
        // Riflesso chiaro in alto a sinistra: da' l'idea di faccia illuminata del cubetto
        float ins = std::max(1.0f, side * 0.22f);
        DrawRectangleRec(Rectangle{ x, y, side - ins, ins }, light);
        DrawRectangleRec(Rectangle{ x, y, ins, side - ins }, light);
    }
}

// Numeri danno flottanti (disegnati dopo le particelle, stessa camera)
// (chiamata da drawParticles tramite coda: vedi drawDamageNumbers)
static void drawDamageNumbers(Camera3D camera){
    for(auto& d: gDmgNums){ if(!d.active) continue;
        Vector2 sc=GetWorldToScreen(d.pos,camera);
        if(sc.x<-60||sc.x>GetScreenWidth()+60||sc.y<-60||sc.y>GetScreenHeight()+60) continue;
        char buf[16]; snprintf(buf,sizeof(buf),"%d",d.value);
        int fs=d.crit?30:21; int tw=MeasureText(buf,fs);
        unsigned char a=(unsigned char)(255*std::clamp(d.life/0.85f,0.0f,1.0f));
        DrawText(buf,(int)sc.x-tw/2+2,(int)sc.y+2,fs,Color{10,6,18,a});
        DrawText(buf,(int)sc.x-tw/2,(int)sc.y,fs,d.crit?Color{255,196,64,a}:Color{255,244,220,a});
    }
}

// Crea il mondo completo a partire dal seed: montagne, sagoma, sentiero,
// diramazioni, topologia e caverne.
static void generateWorld(uint32_t seed, Vector2& outStartNode) {
    // Azzero e preparo gli array del mondo
    gridData.assign(static_cast<size_t>(WORLD_X) * WORLD_Y * WORLD_Z, AIR);
    shapeMask.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0.0f);
    pathMask.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0.0f);
    valleyMask.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0.0f);
    heightMap.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0);
    floatHeightMap.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0.0f);
    pathDistance.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 1e9f);
    chunks.assign(static_cast<size_t>(CHUNKS_X) * CHUNKS_Z, Chunk{});
    biomeMap.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, (uint8_t)BIOME_MEADOW);
    decoOccupancy.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0);
    decoBlocked.assign(static_cast<size_t>(WORLD_X) * WORLD_Z, 0);

    // Seed globale per hash deterministica di colori e decorazioni
    gWorldSeed = seed;
    auto tGen0 = std::chrono::high_resolution_clock::now();

    // Montagne casuali, poi sagoma, sentiero e diramazioni
    generateMassifs(seed);

    std::vector<Vector2> nodes;
    generateShapeAndPath(seed, nodes);

    // Altezze, voxel e caverne
    generateTopology(seed, nodes);
    carveCaverns(nodes);
    carveBranchCaves();
    carveMountainCaves();
    generateVoidPeaks(seed);

    // Punto di partenza: primo nodo del sentiero
    outStartNode = nodes.empty() ? Vector2{ WORLD_X * 0.5f, WORLD_Z * 0.5f } : nodes.front();

    // Biomi, decorazioni, luci e convalida della raggiungibilita'
    generateBiomes(seed, outStartNode);
    generateDecorations(seed, outStartNode);
    validateDecorations(outStartNode);

    // Tempo di generazione misurato e report su stdout e world_report.txt
    auto tGen1 = std::chrono::high_resolution_clock::now();
    gGenMs = std::chrono::duration<float, std::milli>(tGen1 - tGen0).count();
    writeWorldReport(seed);
}

// ----------------------------------------------------------------------------
// FASE 4 (base): Mesh chunk con Face Culling
// ----------------------------------------------------------------------------

// Definizione di una faccia del cubo: direzione, normale, vertici e ombreggiatura
struct FaceDef {
    int dx, dy, dz;
    float normal[3];
    float v[4][3];
    float shade;
};

// Le sei facce del cubo con i rispettivi vertici e fattori di ombreggiatura
static const FaceDef FACES[6] = {
    {  1,  0,  0, {  1,  0,  0 }, { {1,0,1}, {1,0,0}, {1,1,0}, {1,1,1} }, 0.88f },
    { -1,  0,  0, { -1,  0,  0 }, { {0,0,0}, {0,0,1}, {0,1,1}, {0,1,0} }, 0.84f },
    {  0,  1,  0, {  0,  1,  0 }, { {0,1,1}, {1,1,1}, {1,1,0}, {0,1,0} }, 1.00f },
    {  0, -1,  0, {  0, -1,  0 }, { {0,0,0}, {1,0,0}, {1,0,1}, {0,0,1} }, 0.50f },
    {  0,  0,  1, {  0,  0,  1 }, { {0,0,1}, {1,0,1}, {1,1,1}, {0,1,1} }, 0.90f },
    {  0,  0, -1, {  0,  0, -1 }, { {1,0,0}, {0,0,0}, {0,1,0}, {1,1,0} }, 0.80f },
};

// Colore di un blocco. Per le zone tecniche restituisce i colori originali
// (toggle F1 e finestra di debug). Per i materiali nuovi usa la palette artistica.
static Color getBlockColor(uint8_t id) {
    switch (id) {
        // zone tecniche: colori originali invariati
        case PLAIN: return RED;
        case SLOPE: return GREEN;
        case PEAK:  return YELLOW;
        case WALL:  return ORANGE;
        case VOID_PEAK: return YELLOW;
        case VOID_ROCK: return ORANGE;
        default:    return artisticPalette(id);
    }
}

// Ambient occlusion per-vertice (stile Minecraft): per ogni vertice di una
// faccia guardo le due celle laterali e quella diagonale nel piano davanti
// alla faccia. Piu' celle solide ci sono, piu' il vertice e' in ombra.
// Questo da' profondita' vera agli angoli invece del colore piatto.
static float vertexAO(int x, int y, int z, const FaceDef& F, const float* v) {
    // Cella davanti alla faccia
    int nx = x + F.dx, ny = y + F.dy, nz = z + F.dz;
    // Segni del vertice lungo i due assi tangenti alla faccia
    int sx = (v[0] > 0.5f) ? 1 : -1;
    int sy = (v[1] > 0.5f) ? 1 : -1;
    int sz = (v[2] > 0.5f) ? 1 : -1;
    int s1, s2, corner;
    if (F.dx != 0) {        // faccia su X: tangenti Y e Z
        s1     = isSolid(nx, ny + sy, nz) ? 1 : 0;
        s2     = isSolid(nx, ny, nz + sz) ? 1 : 0;
        corner = isSolid(nx, ny + sy, nz + sz) ? 1 : 0;
    } else if (F.dy != 0) { // faccia su Y: tangenti X e Z
        s1     = isSolid(nx + sx, ny, nz) ? 1 : 0;
        s2     = isSolid(nx, ny, nz + sz) ? 1 : 0;
        corner = isSolid(nx + sx, ny, nz + sz) ? 1 : 0;
    } else {                // faccia su Z: tangenti X e Y
        s1     = isSolid(nx + sx, ny, nz) ? 1 : 0;
        s2     = isSolid(nx, ny + sy, nz) ? 1 : 0;
        corner = isSolid(nx + sx, ny + sy, nz) ? 1 : 0;
    }
    int level = (s1 && s2) ? 0 : (3 - (s1 + s2 + corner)); // 0 = buio, 3 = pieno sole
    static const float AO_CURVE[4] = { 0.68f, 0.79f, 0.90f, 1.0f };
    return AO_CURVE[level];
}

// ----------------------------------------------------------------------------
// Prop complesse in micro-voxel 1/4 (griglia 4x per asse rispetto al terreno)
// ----------------------------------------------------------------------------
// Ogni voxel prop complesso viene ricreato come 4x4x4 micro-voxel con:
//  - smusso (bevel) di 1 micro-voxel su spigoli e angoli esposti: le
//    silhouette diventano ottagonali/gradinate invece che a cubo pieno;
//  - erosione superficiale a chiazze 2x2 micro per materiale (pietra,
//    legno consumato, intonaco, tegole...): rilievo vero, non solo colore;
//  - scanalature orizzontali di giunto ogni 2 voxel su legno/pietra/
//    intonaco: linee d'ombra geometriche;
//  - AO per-vertice calcolata sulla griglia micro: profondita' negli
//    incavi, sotto le gronde e tra le travi.
// Le facce micro vengono fuse con greedy meshing 2D (stesso colore+AO):
// le pareti piane tornano rettangoli grandi, il budget vertici resta sotto
// controllo e niente shimmering (pattern deterministici, nessuna variazione
// per frame). Foglie, erba, acqua e terreno restano alla griglia piena:
// sono gia' leggibili e costerebbero troppo in micro-voxel.
constexpr int MICRO_DIV = 4; // micro-voxel per lato di un voxel terreno
static long gMicroDrawnQuads = 0;
static long gMicroDrawnVertices = 0;
static int gMicroMaxChunkQuads = 0;

static inline bool isMicroPropId(uint8_t id) {
    switch (id) {
        case WOOD: case WOOD_DARK: case WOOD_LIGHT: case WOOD_WEATHERED: case BARK:
        case STONE_BRICK: case STONE_LIGHT: case STONE_WORN: case MORTAR:
        case ROCK: case ROCK_DARK: case CLIFF: case MOSS:
        case ROOF_RED: case ROOF_DARK: case TILE_LIGHT: case TILE_DARK: case CLAY:
        case PLASTER: case PLASTER_WORN:
        case FABRIC_RED: case FABRIC_WHITE: case CLOTH_BLUE: case FABRIC_GREEN:
        case FABRIC_PURPLE: case HAY: case LEATHER: case ROPE:
        case METAL_DARK: case IRON: case BRASS: case ORE: case ASH:
        case LANTERN: case WINDOW_GLOW: case WINDOW_AMBER: case WINDOW_CORE:
        case GLASS: case EMBER:
        case CRYSTAL_CYAN: case CRYSTAL_PURPLE: case CRYSTAL_BLUE:
        case PORTAL: case PORTAL_CORE:
        case PRODUCE_RED: case PRODUCE_YELLOW:
            return true;
        default:
            return false;
    }
}

// Probabilita' di erosione superficiale per materiale (0 = liscio)
static inline float microErosion(uint8_t id) {
    switch (id) {
        case ROCK: case ROCK_DARK: case CLIFF: case STONE_WORN: case ASH: return 0.16f;
        case STONE_BRICK: case STONE_LIGHT: case MORTAR: case MOSS: return 0.10f;
        case PLASTER_WORN: case CLAY: case TILE_DARK: return 0.09f;
        case WOOD_WEATHERED: case BARK: case ROOF_DARK: return 0.08f;
        case WOOD: case WOOD_DARK: case ROOF_RED: case TILE_LIGHT: case PLASTER: return 0.045f;
        case FABRIC_RED: case FABRIC_WHITE: case CLOTH_BLUE: case FABRIC_GREEN:
        case FABRIC_PURPLE: case HAY: case LEATHER: return 0.04f;
        case CRYSTAL_CYAN: case CRYSTAL_PURPLE: case CRYSTAL_BLUE: case ORE: return 0.06f;
        default: return 0.0f; // metallo, vetro, emissivi: superfici lisce
    }
}

// Maschera direzioni esposte del voxel padre (bit d = FACES[d] verso aria)
static inline int microExposedMask(int x, int y, int z) {
    int mask = 0;
    for (int d = 0; d < 6; d++) {
        int nx = x + FACES[d].dx, ny = y + FACES[d].dy, nz = z + FACES[d].dz;
        if (!inWorld(nx, ny, nz)) { mask |= (1 << d); continue; }
        uint8_t nid = gridData[gridIdx(nx, ny, nz)];
        if (nid == AIR || nid == GRASS_TUFT || nid == WATER || nid == WATER_DEEP || nid == WATER_FOAM)
            mask |= (1 << d);
    }
    return mask;
}

// La cella micro (lx,ly,lz in 0..3) del voxel padre e' solida?
static bool microCellSolid(int px, int py, int pz, uint8_t id, int exposed,
                           int lx, int ly, int lz) {
    // Estremi verso facce esposte: 2+ = spigolo/angolo -> smusso
    bool ex = (lx == 0 && (exposed & (1 << 1))) || (lx == 3 && (exposed & (1 << 0)));
    bool ey = (ly == 0 && (exposed & (1 << 3))) || (ly == 3 && (exposed & (1 << 2)));
    bool ez = (lz == 0 && (exposed & (1 << 5))) || (lz == 3 && (exposed & (1 << 4)));
    int extremes = (ex ? 1 : 0) + (ey ? 1 : 0) + (ez ? 1 : 0);
    if (extremes >= 2) return false; // bevel 1 micro-voxel
    if (extremes == 1) {
        int mx = px * MICRO_DIV + lx, my = py * MICRO_DIV + ly, mz = pz * MICRO_DIV + lz;
        // Scanalatura di giunto orizzontale sulle facce laterali
        if ((ex || ez) && (my % 8 == 0) &&
            (id == WOOD || id == WOOD_DARK || id == WOOD_LIGHT || id == WOOD_WEATHERED ||
             id == STONE_BRICK || id == STONE_LIGHT || id == STONE_WORN ||
             id == MORTAR))
            return false;
        // Erosione a chiazze: mai sulla faccia inferiore (niente prop sospese)
        float ero = microErosion(id);
        if (ero > 0.0f && !(ly == 0 && (exposed & (1 << 3)))) {
            float patch = hash3D(mx / 2, my / 2, mz / 2, gWorldSeed ^ 0x6d696372u ^ (uint32_t)id);
            if (patch < ero)
                return false;
        }
    }
    return true;
}

// Occupanza micro globale (coordinate micro): terreno/foglie = pieno,
// aria/acqua = vuoto, prop micro = regola bevel/erosione del padre.
static bool microSolidGlobal(int mx, int my, int mz) {
    int px = (mx >= 0) ? mx / MICRO_DIV : -1;
    int py = (my >= 0) ? my / MICRO_DIV : -1;
    int pz = (mz >= 0) ? mz / MICRO_DIV : -1;
    if (!inWorld(px, py, pz)) return false;
    uint8_t id = gridData[gridIdx(px, py, pz)];
    if (id == AIR || id == GRASS_TUFT || id == WATER || id == WATER_DEEP || id == WATER_FOAM)
        return false;
    if (!isMicroPropId(id)) return true;
    return microCellSolid(px, py, pz, id, microExposedMask(px, py, pz),
                          mx - px * MICRO_DIV, my - py * MICRO_DIV, mz - pz * MICRO_DIV);
}

// Costruisce (o ricostruisce) la mesh di un chunk con GREEDY MESHING:
// facce coplanari dello stesso colore vengono fuse in rettangoli grandi.
// Prima ogni voxel esposto era una faccia singola da pochi pixel: milioni
// di micro-facce con shade/AO diversi = shimmering continuo in movimento.
// Ora colore piatto per materiale+direzione, niente variazione per-voxel,
// niente AO per-vertice sul terreno: superfici grandi e temporalmente stabili.
static void buildChunkMesh(int cx, int cz) {
    Chunk& chunk = getChunk(cx, cz);
    if (chunk.hasMesh) {
        UnloadMesh(chunk.mesh);
        chunk.mesh = Mesh{ 0 };
        chunk.hasMesh = false;
    }
    for (Mesh& mm : chunk.microMeshes) UnloadMesh(mm);
    chunk.microMeshes.clear();
    chunk.microVertexCount = 0;
    chunk.microQuadCount = 0;
    chunk.microRawFaces = 0;

    std::vector<float> verts, norms;
    std::vector<unsigned char> cols;
    std::vector<unsigned short> idxs;
    verts.reserve(1 << 15);
    norms.reserve(1 << 15);
    cols.reserve(1 << 15);

    const int x0 = cx * CHUNK_SIZE;
    const int z0 = cz * CHUNK_SIZE;

    auto faceColorKey = [&](int x, int y, int z, const FaceDef& F) -> uint32_t {
        uint8_t id = gridData[gridIdx(x, y, z)];
        bool emissive = isEmissiveBlock(id);
        Color base;
        if (gDebugZoneColors && id <= VOID_ROCK) base = getBlockColor(id);
        else if (id <= VOID_ROCK) base = terrainArtColor(x, y, z, id);
        else base = getBlockColor(id);
        float shade = emissive ? 1.0f : F.shade;
        unsigned char r = (unsigned char)std::clamp(base.r * shade, 0.0f, 255.0f);
        unsigned char g = (unsigned char)std::clamp(base.g * shade, 0.0f, 255.0f);
        unsigned char b = (unsigned char)std::clamp(base.b * shade, 0.0f, 255.0f);
        bool foliage = (id==LEAVES||id==LEAVES_DARK||id==LEAVES_LIGHT||id==LEAVES_PINK||id==LEAVES_PINK_LIGHT||id==LEAVES_PINK_DARK||id==VINE||id==CROP);
        // Alpha = codice materiale per lo shader (output resta opaco):
        // 250 legno, 246 pietra, 242 tegole, 238 tessuto, 234 metallo,
        // 230 foglie, 226 corda/cuoio, 222 intonaco, 200 emissivo,
        // 175 vetro, 140 acqua, 80 void, 255 terreno/default.
        unsigned char a = 255;
        if (id == WINDOW_CORE) a = 186;
        else if (id == WINDOW_AMBER || id == WINDOW_GLOW) a = 192;
        else if (id == PORTAL_CORE) a = 198;
        else if (id == PORTAL) a = 202;
        else if (id == LANTERN || id == EMBER || id == LAVA) a = 208;
        else if (emissive) a = 200;
        else if (id == GLASS) a = 175;
        else if (id == WATER || id == WATER_DEEP) a = 140;
        else if (id == WATER_FOAM) a = 150;
        else if (id == VOID_PEAK || id == VOID_ROCK) a = 80;
        else if (foliage) a = 230;
        else if (id==WOOD||id==WOOD_DARK||id==WOOD_LIGHT||id==WOOD_WEATHERED||id==BARK) a = 250;
        else if (id==ROCK||id==ROCK_DARK||id==STONE_BRICK||id==STONE_LIGHT||id==STONE_WORN||id==MORTAR||id==ORE||id==ASH) a = 246;
        else if (id==ROOF_RED||id==ROOF_DARK||id==TILE_LIGHT||id==TILE_DARK||id==CLAY) a = 242;
        else if (id==FABRIC_RED||id==FABRIC_WHITE||id==CLOTH_BLUE||id==FABRIC_GREEN||id==FABRIC_PURPLE||id==HAY) a = 238;
        else if (id==METAL_DARK||id==IRON||id==BRASS) a = 234;
        else if (id==ROPE||id==LEATHER) a = 226;
        else if (id==PLASTER||id==PLASTER_WORN) a = 222;
        return ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | a;
    };

    // Per ogni direzione: maschera 2D delle facce esposte su ogni fetta,
    // poi rettangoli greedy massimi con la stessa chiave colore.
    for (int f = 0; f < 6; f++) {
        const FaceDef& F = FACES[f];
        const int axis = (F.dx != 0) ? 0 : ((F.dy != 0) ? 1 : 2);
        const int sliceCount = (axis == 1) ? WORLD_Y : CHUNK_SIZE;
        const int uCount = CHUNK_SIZE;
        const int vCount = (axis == 1) ? CHUNK_SIZE : WORLD_Y;
        std::vector<uint32_t> mask((size_t)uCount * vCount);

        auto voxelAt = [&](int slice, int u, int v, int& x, int& y, int& z) {
            if (axis == 0)      { x = x0 + slice; y = v; z = z0 + u; }
            else if (axis == 1) { x = x0 + u; y = slice; z = z0 + v; }
            else                { x = x0 + u; y = v; z = z0 + slice; }
        };

        for (int slice = 0; slice < sliceCount; slice++) {
            std::fill(mask.begin(), mask.end(), 0u);
            for (int v = 0; v < vCount; v++) {
                for (int u = 0; u < uCount; u++) {
                    int x, y, z;
                    voxelAt(slice, u, v, x, y, z);
                    uint8_t vid = gridData[gridIdx(x, y, z)];
                    if (vid == AIR) continue;
                    if (vid == GRASS_TUFT) continue; // ciuffi 1 voxel = confetti scintillanti
                    if (isMicroPropId(vid)) continue; // prop complesse: mesh micro-voxel 1/4 sotto
                    {
                        int nx3 = x + F.dx, ny3 = y + F.dy, nz3 = z + F.dz;
                        if (inWorld(nx3, ny3, nz3)) {
                            uint8_t nid = gridData[gridIdx(nx3, ny3, nz3)];
                            if (nid != AIR && nid != GRASS_TUFT) continue;
                        }
                    }
                    // Nessun shell culling: ogni faccia esposta verso aria puo'
                    // essere parete/pavimento di grotta o bordo isola. Rimoverla
                    // apriva buchi neri nel terreno e lasciava decorazioni
                    // sospese sopra il void. Il greedy meshing tiene basso
                    // il numero di vertici senza cancellare geometria visibile.
                    mask[(size_t)v * uCount + u] = faceColorKey(x, y, z, F);
                }
            }

            for (int v = 0; v < vCount; v++) {
                for (int u = 0; u < uCount; u++) {
                    uint32_t key = mask[(size_t)v * uCount + u];
                    if (key == 0) continue;
                    int w = 1;
                    while (u + w < uCount && mask[(size_t)v * uCount + u + w] == key) w++;
                    int h = 1;
                    bool grow = true;
                    while (v + h < vCount && grow) {
                        for (int du = 0; du < w; du++) {
                            if (mask[(size_t)(v + h) * uCount + u + du] != key) { grow = false; break; }
                        }
                        if (grow) h++;
                    }
                    for (int dv = 0; dv < h; dv++)
                        for (int du = 0; du < w; du++)
                            mask[(size_t)(v + dv) * uCount + u + du] = 0;

                    // Quattro angoli del rettangolo, ordine/winding della faccia originale
                    unsigned short baseIdx = (unsigned short)(verts.size() / 3);
                    const int order[6] = { 0, 1, 2, 0, 2, 3 };
                    for (int k = 0; k < 6; k++) idxs.push_back(baseIdx + (unsigned short)order[k]);
                    for (int k = 0; k < 4; k++) {
                        const float* p = F.v[k];
                        float lx, ly, lz;
                        if (axis == 0) {
                            lx = (slice + p[0]) * CUBE_SIZE;
                            ly = (v + p[1] * h) * CUBE_SIZE;
                            lz = (u + p[2] * w) * CUBE_SIZE;
                        } else if (axis == 1) {
                            lx = (u + p[0] * w) * CUBE_SIZE;
                            ly = (slice + p[1]) * CUBE_SIZE;
                            lz = (v + p[2] * h) * CUBE_SIZE;
                        } else {
                            lx = (u + p[0] * w) * CUBE_SIZE;
                            ly = (v + p[1] * h) * CUBE_SIZE;
                            lz = (slice + p[2]) * CUBE_SIZE;
                        }
                        verts.push_back(lx); verts.push_back(ly); verts.push_back(lz);
                        norms.push_back(F.normal[0]); norms.push_back(F.normal[1]); norms.push_back(F.normal[2]);
                        cols.push_back((unsigned char)(key >> 24));
                        cols.push_back((unsigned char)(key >> 16));
                        cols.push_back((unsigned char)(key >> 8));
                        cols.push_back((unsigned char)key);
                    }
                }
            }
        }
    }

    // --- Prop complesse micro-voxel 1/4: facce esposte + greedy 2D ---
    {
        struct MicroFace { int axis, dir, plane, u, v; uint64_t key; };
        std::vector<MicroFace> mfaces;
        const float AO_CURVE_M[4] = { 0.55f, 0.72f, 0.88f, 1.0f };
        (void)AO_CURVE_M;
        for (int pz = z0; pz < z0 + CHUNK_SIZE; pz++)
        for (int px = x0; px < x0 + CHUNK_SIZE; px++)
        for (int py = 0; py < WORLD_Y; py++) {
            uint8_t id = gridData[gridIdx(px, py, pz)];
            if (!isMicroPropId(id)) continue;
            int exposed = microExposedMask(px, py, pz);
            if (exposed == 0) continue; // voxel prop sepolto: nessuna faccia
            uint32_t colorKey[6] = {0,0,0,0,0,0};
            bool colorDone[6] = {false,false,false,false,false,false};
            for (int lz = 0; lz < MICRO_DIV; lz++)
            for (int ly = 0; ly < MICRO_DIV; ly++)
            for (int lx = 0; lx < MICRO_DIV; lx++) {
                if (!microCellSolid(px, py, pz, id, exposed, lx, ly, lz)) continue;
                int mx = px * MICRO_DIV + lx, my = py * MICRO_DIV + ly, mz = pz * MICRO_DIV + lz;
                for (int d = 0; d < 6; d++) {
                    const FaceDef& F = FACES[d];
                    if (microSolidGlobal(mx + F.dx, my + F.dy, mz + F.dz)) continue;
                    if (!colorDone[d]) { colorKey[d] = faceColorKey(px, py, pz, F); colorDone[d] = true; }
                    // AO per-vertice sulla griglia micro
                    int aoPacked = 0;
                    int fx = mx + F.dx, fy = my + F.dy, fz = mz + F.dz;
                    for (int k = 0; k < 4; k++) {
                        const float* vv = F.v[k];
                        int sx = (vv[0] > 0.5f) ? 1 : -1;
                        int sy = (vv[1] > 0.5f) ? 1 : -1;
                        int sz = (vv[2] > 0.5f) ? 1 : -1;
                        int s1, s2, corner;
                        if (F.dx != 0) {
                            s1 = microSolidGlobal(fx, fy + sy, fz) ? 1 : 0;
                            s2 = microSolidGlobal(fx, fy, fz + sz) ? 1 : 0;
                            corner = microSolidGlobal(fx, fy + sy, fz + sz) ? 1 : 0;
                        } else if (F.dy != 0) {
                            s1 = microSolidGlobal(fx + sx, fy, fz) ? 1 : 0;
                            s2 = microSolidGlobal(fx, fy, fz + sz) ? 1 : 0;
                            corner = microSolidGlobal(fx + sx, fy, fz + sz) ? 1 : 0;
                        } else {
                            s1 = microSolidGlobal(fx + sx, fy, fz) ? 1 : 0;
                            s2 = microSolidGlobal(fx, fy + sy, fz) ? 1 : 0;
                            corner = microSolidGlobal(fx + sx, fy + sy, fz) ? 1 : 0;
                        }
                        int level = (s1 && s2) ? 0 : (3 - (s1 + s2 + corner));
                        if (level == 2) level = 1;
                        aoPacked |= (level << (k * 2));
                    }
                    int axis = (F.dx != 0) ? 0 : ((F.dy != 0) ? 1 : 2);
                    MicroFace mf;
                    mf.axis = axis; mf.dir = d;
                    if (axis == 0)      { mf.plane = mx; mf.u = mz; mf.v = my; }
                    else if (axis == 1) { mf.plane = my; mf.u = mx; mf.v = mz; }
                    else                { mf.plane = mz; mf.u = mx; mf.v = my; }
                    mf.key = ((uint64_t)colorKey[d] << 16) | (uint64_t)(uint16_t)aoPacked;
                    mfaces.push_back(mf);
                }
            }
        }
        chunk.microRawFaces = (int)mfaces.size();
        std::sort(mfaces.begin(), mfaces.end(), [](const MicroFace& a, const MicroFace& b) {
            if (a.axis != b.axis) return a.axis < b.axis;
            if (a.dir != b.dir) return a.dir < b.dir;
            if (a.plane != b.plane) return a.plane < b.plane;
            if (a.v != b.v) return a.v < b.v;
            return a.u < b.u;
        });

        std::vector<float> mv, mn;
        std::vector<unsigned char> mc;
        std::vector<unsigned short> mi;
        auto flushMicro = [&]() {
            if (mv.empty()) return;
            Mesh m = { 0 };
            m.vertexCount = (int)(mv.size() / 3);
            m.triangleCount = (int)(mi.size() / 3);
            m.vertices = (float*)MemAlloc(mv.size() * sizeof(float));
            memcpy(m.vertices, mv.data(), mv.size() * sizeof(float));
            m.normals = (float*)MemAlloc(mn.size() * sizeof(float));
            memcpy(m.normals, mn.data(), mn.size() * sizeof(float));
            m.colors = (unsigned char*)MemAlloc(mc.size() * sizeof(unsigned char));
            memcpy(m.colors, mc.data(), mc.size() * sizeof(unsigned char));
            m.indices = (unsigned short*)MemAlloc(mi.size() * sizeof(unsigned short));
            memcpy(m.indices, mi.data(), mi.size() * sizeof(unsigned short));
            UploadMesh(&m, false);
            chunk.microMeshes.push_back(m);
            chunk.microVertexCount += m.vertexCount;
            mv.clear(); mn.clear(); mc.clear(); mi.clear();
        };

        const float MS = CUBE_SIZE / (float)MICRO_DIV;
        size_t gi = 0;
        while (gi < mfaces.size()) {
            size_t gj = gi;
            while (gj < mfaces.size() && mfaces[gj].axis == mfaces[gi].axis &&
                   mfaces[gj].dir == mfaces[gi].dir && mfaces[gj].plane == mfaces[gi].plane) gj++;
            std::unordered_map<int64_t, uint64_t> plane;
            plane.reserve((gj - gi) * 2);
            for (size_t i = gi; i < gj; i++)
                plane[((int64_t)(mfaces[i].v + 4096) << 32) | (uint32_t)(mfaces[i].u + 4096)] = mfaces[i].key;
            const FaceDef& F = FACES[mfaces[gi].dir];
            int axis = mfaces[gi].axis;
            int uComp = (axis == 0) ? 2 : 0;
            int vComp = (axis == 1) ? 2 : 1;
            for (size_t i = gi; i < gj; i++) {
                int u = mfaces[i].u, v = mfaces[i].v;
                auto it = plane.find(((int64_t)(v + 4096) << 32) | (uint32_t)(u + 4096));
                if (it == plane.end()) continue;
                uint64_t key = it->second;
                int w = 1;
                while (true) {
                    auto it2 = plane.find(((int64_t)(v + 4096) << 32) | (uint32_t)(u + w + 4096));
                    if (it2 == plane.end() || it2->second != key) break;
                    w++;
                }
                int h = 1;
                bool grow = true;
                while (grow) {
                    for (int du = 0; du < w; du++) {
                        auto it2 = plane.find(((int64_t)(v + h + 4096) << 32) | (uint32_t)(u + du + 4096));
                        if (it2 == plane.end() || it2->second != key) { grow = false; break; }
                    }
                    if (grow) h++;
                }
                for (int dv = 0; dv < h; dv++)
                    for (int du = 0; du < w; du++)
                        plane.erase(((int64_t)(v + dv + 4096) << 32) | (uint32_t)(u + du + 4096));

                if ((int)(mv.size() / 3) >= 60000) flushMicro();
                unsigned short baseIdx = (unsigned short)(mv.size() / 3);
                const int order[6] = { 0, 1, 2, 0, 2, 3 };
                for (int k = 0; k < 6; k++) mi.push_back(baseIdx + (unsigned short)order[k]);
                uint32_t colorKey = (uint32_t)(key >> 16);
                int aoPacked = (int)(key & 0xffff);
                int cell[3];
                if (axis == 0)      { cell[0] = mfaces[i].plane; cell[1] = v; cell[2] = u; }
                else if (axis == 1) { cell[0] = u; cell[1] = mfaces[i].plane; cell[2] = v; }
                else                { cell[0] = u; cell[1] = v; cell[2] = mfaces[i].plane; }
                for (int k = 0; k < 4; k++) {
                    const float* p = F.v[k];
                    float off[3];
                    off[axis] = p[axis];
                    off[uComp] = p[uComp] * (float)w;
                    off[vComp] = p[vComp] * (float)h;
                    float lx2 = (cell[0] - x0 * MICRO_DIV + off[0]) * MS;
                    float ly2 = (cell[1] + off[1]) * MS;
                    float lz2 = (cell[2] - z0 * MICRO_DIV + off[2]) * MS;
                    mv.push_back(lx2); mv.push_back(ly2); mv.push_back(lz2);
                    mn.push_back(F.normal[0]); mn.push_back(F.normal[1]); mn.push_back(F.normal[2]);
                    float ao = AO_CURVE_M[(aoPacked >> (k * 2)) & 3];
                    mc.push_back((unsigned char)std::clamp(((colorKey >> 24) & 0xff) * ao, 0.0f, 255.0f));
                    mc.push_back((unsigned char)std::clamp(((colorKey >> 16) & 0xff) * ao, 0.0f, 255.0f));
                    mc.push_back((unsigned char)std::clamp(((colorKey >> 8) & 0xff) * ao, 0.0f, 255.0f));
                    mc.push_back((unsigned char)(colorKey & 0xff));
                }
                chunk.microQuadCount++;
            }
            gi = gj;
        }
        flushMicro();
        if (chunk.microQuadCount > gMicroMaxChunkQuads) gMicroMaxChunkQuads = chunk.microQuadCount;
    }

    int vertexCount = (int)(verts.size() / 3);
    chunk.vertexCount = vertexCount;
    if (vertexCount > 0) {
        Mesh m = { 0 };
        m.vertexCount   = vertexCount;
        m.triangleCount = (int)(idxs.size() / 3);
        m.vertices = (float*)MemAlloc(verts.size() * sizeof(float));
        memcpy(m.vertices, verts.data(), verts.size() * sizeof(float));
        m.normals = (float*)MemAlloc(norms.size() * sizeof(float));
        memcpy(m.normals, norms.data(), norms.size() * sizeof(float));
        m.colors = (unsigned char*)MemAlloc(cols.size() * sizeof(unsigned char));
        memcpy(m.colors, cols.data(), cols.size() * sizeof(unsigned char));
        m.indices = (unsigned short*)MemAlloc(idxs.size() * sizeof(unsigned short));
        memcpy(m.indices, idxs.data(), idxs.size() * sizeof(unsigned short));
        UploadMesh(&m, false);
        chunk.mesh = m;
        chunk.hasMesh = true;
    }
    chunk.isDirty = false;
}


// ----------------------------------------------------------------------------
// Dungeon sotterranei istanziati (environment separato)
// Scelta: niente scavo nella heightmap di superficie. Ogni ingresso carica
// lo stesso sistema con seed derivato: layout deterministico, collisioni
// proprie, camera cutaway e ritorno esatto al punto di ingresso.
// ----------------------------------------------------------------------------
constexpr int DUN_X = 448, DUN_Y = 36, DUN_Z = 368; // Night29: griglia allargata, camere/corridoi proporzionati boss+party
static std::vector<uint8_t> gDunGrid, gDunCarved, gDunBlocked;
struct DunRoom { int x, z, w, d; const char* name; int role; int degree; int depth; int shape; int variant; int event; };
static std::vector<DunRoom> gDunRooms;
struct DunEdge { int a, b, width; bool horizFirst; bool loop; };
static std::vector<DunEdge> gDunEdges;
struct DunLoot { int x, z; bool taken; };
static std::vector<DunLoot> gDunLoot;
static int gDunDoorX = 80, gDunDoorZ = 58, gDunDoorSpan = 5;
static bool gDunDoorOpen = false, gDunDoorHorizontal = false;
static Vector2 gDunSpawn{20, 56}, gDunExit{14, 50}, gDunVault{92, 58};
static Vector2 gDunAltar{61, 63}, gDunPool{61, 21}, gDunBridgeSpot{39, 58};
static long gDunVertices = 0;
static int gDunKind = 0;
static int gDunGenCounter = 0; // Night34: invalida cache minimappa
static inline size_t dunIdx(int x,int y,int z){ return ((size_t)x*DUN_Y+y)*DUN_Z+z; }
static inline size_t dunMapIdx(int x,int z){ return (size_t)x*DUN_Z+z; }
static bool dunIn(int x,int y,int z){ return x>=0&&x<DUN_X&&y>=0&&y<DUN_Y&&z>=0&&z<DUN_Z; }
static void dunSet(int x,int y,int z,uint8_t id){ if(dunIn(x,y,z)) gDunGrid[dunIdx(x,y,z)]=id; }
static uint8_t dunGet(int x,int y,int z){ return dunIn(x,y,z)?gDunGrid[dunIdx(x,y,z)]:ROCK_DARK; }
static void dunBox(int x0,int y0,int z0,int x1,int y1,int z1,uint8_t id){
    for(int y=std::min(y0,y1);y<=std::max(y0,y1);y++)
      for(int z=std::min(z0,z1);z<=std::max(z0,z1);z++)
        for(int x=std::min(x0,x1);x<=std::max(x0,x1);x++) dunSet(x,y,z,id);
}
static void dunCarveRect(int x,int z,int w,int d,uint32_t seed){
    for(int zz=z;zz<z+d;zz++) for(int xx=x;xx<x+w;xx++){
        if(xx<1||xx>=DUN_X-1||zz<1||zz>=DUN_Z-1) continue;
        gDunCarved[dunMapIdx(xx,zz)]=1;
        float h=hash3D(xx,0,zz,seed);
        uint8_t fm = gDunKind==1 ? (h<0.42f?GRASS:(h<0.72f?MOSS:PATH_DIRT)) :
                     gDunKind==2 ? (h<0.18f?SNOW:(h<0.58f?ROCK:STONE_WORN)) :
                     gDunKind==3 ? (h<0.48f?STONE_WORN:(h<0.80f?STONE_BRICK:ROCK_DARK)) :
                     gDunKind==4 ? (h<0.34f?SAND:(h<0.68f?TILE_LIGHT:(h<0.88f?STONE_WORN:BRASS))) :
                     (h<0.16f?MOSS:(h<0.55f?STONE_WORN:STONE_LIGHT));
        dunSet(xx,0,zz,fm);
        if((xx%8==0||zz%8==0)&&h<0.7f) dunSet(xx,0,zz,gDunKind==1?PATH_STONE:(gDunKind==3?ROCK_DARK:MORTAR));
    }
}
// Forma stanza: 0 rettangolo, 1 L (angolo tagliato), 2 T (barra+stelo),
// 3 croce. variant sceglie rotazione/angolo. Centro sempre scavato.
static bool dunRoomCell(const DunRoom& r,int x,int z){
    int lx=x-r.x, lz=z-r.z;
    if(lx<0||lx>=r.w||lz<0||lz>=r.d) return false;
    if(r.shape==1){ int cw=r.w*45/100, cd=r.d*45/100;
        bool inX=(r.variant&1)?(lx>=r.w-cw):(lx<cw);
        bool inZ=(r.variant&2)?(lz>=r.d-cd):(lz<cd);
        return !(inX&&inZ); }
    if(r.shape==2){ int bar=r.d*42/100, stem=r.w*40/100;
        int sx=(r.w-stem)/2;
        if(r.variant==0) return lz<bar || (lx>=sx&&lx<sx+stem);
        if(r.variant==1) return lz>=r.d-bar || (lx>=sx&&lx<sx+stem);
        int barX=r.w*42/100, stemZ=r.d*40/100, sz=(r.d-stemZ)/2;
        if(r.variant==2) return lx<barX || (lz>=sz&&lz<sz+stemZ);
        return lx>=r.w-barX || (lz>=sz&&lz<sz+stemZ); }
    if(r.shape==3){ int armX=r.w*38/100, armZ=r.d*38/100;
        int sx=(r.w-armX)/2, sz=(r.d-armZ)/2;
        return (lx>=sx&&lx<sx+armX)||(lz>=sz&&lz<sz+armZ); }
    return true;
}
static void dunCarveRoom(const DunRoom& r,uint32_t seed){
    for(int z=r.z;z<r.z+r.d;z++)for(int x=r.x;x<r.x+r.w;x++)
        if(dunRoomCell(r,x,z)) dunCarveRect(x,z,1,1,seed);
}
static void dunCorridor(int x0,int z0,int x1,int z1,int width,uint32_t seed){
    int x=x0,z=z0;
    while(x!=x1){ dunCarveRect(std::min(x,x+width-1),z-width/2,width,width,seed); x+=(x1>x?1:-1); }
    while(z!=z1){ dunCarveRect(x-width/2,std::min(z,z+width-1),width,width,seed); z+=(z1>z?1:-1); }
    dunCarveRect(x-width/2,z-width/2,width,width,seed);
}
static void dunLight(int x,int y,int z,Color c,float r,float inten,uint8_t kind){
    LightSource l; l.pos={(x+0.5f)*CUBE_SIZE,(float)y*CUBE_SIZE,(z+0.5f)*CUBE_SIZE};
    l.color=c; l.radius=r; l.intensity=inten; l.kind=kind; l.phase=0; l.speed=1;
    gDunLights.push_back(l);
}
static void dunTorch(int x,int z){
    dunBox(x,1,z,x,4,z,WOOD_DARK); dunSet(x,5,z,IRON); dunSet(x,6,z,LANTERN);
    gDunBlocked[dunMapIdx(x,z)]=1;
    dunLight(x,7,z,Color{255,184,96,255},4.6f,1.25f,LIGHT_LANTERN);
}
static void dunCrystal(int x,int z,bool purple,int h){
    uint8_t id=purple?CRYSTAL_PURPLE:CRYSTAL_CYAN;
    for(int y=1;y<=h;y++){ int r=(y>h-2)?0:1;
        for(int dz=-r;dz<=r;dz++)for(int dx=-r;dx<=r;dx++) if(abs(dx)+abs(dz)<=r) dunSet(x+dx,y,z+dz,id); }
    gDunBlocked[dunMapIdx(x,z)]=1;
    dunLight(x,h+2,z,purple?Color{178,110,255,255}:Color{96,220,255,255},4.0f,1.05f,
             purple?LIGHT_CRYSTAL_PURPLE:LIGHT_CRYSTAL_CYAN);
}
static void dunChest(int x,int z){
    dunBox(x,1,z,x+3,2,z+2,WOOD_DARK); dunBox(x,3,z,x+3,3,z+2,WOOD);
    dunSet(x+1,2,z+2,BRASS); dunSet(x+2,2,z+2,BRASS);
    for(int dz=0;dz<=2;dz++)for(int dx=0;dx<=3;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
    gDunLoot.push_back(DunLoot{x+1,z+3,false});
}
// Night 30: arredi stilistici dungeon (casse, rastrelliere armi, bare, catene)
static void dunCrateStack(int x,int z){
    dunBox(x,1,z,x+3,3,z+3,WOOD);
    for(int i=0;i<=3;i++){ // telaio scuro + angolari ottone
        dunBox(x+i,1,z,x+i,3,z,WOOD_DARK); dunBox(x+i,1,z+3,x+i,3,z+3,WOOD_DARK);
        dunBox(x,1,z+i,x,3,z+i,WOOD_DARK); dunBox(x+3,1,z+i,x+3,3,z+i,WOOD_DARK); }
    dunSet(x,4,z,BRASS); dunSet(x+3,4,z,BRASS); dunSet(x,4,z+3,BRASS); dunSet(x+3,4,z+3,BRASS);
    dunBox(x+1,4,z+1,x+3,5,z+3,WOOD_LIGHT); dunBox(x+1,6,z+1,x+3,6,z+3,WOOD_DARK); // cassa piccola sopra
    dunBox(x,1,z+4,x+1,2,z+5,WOOD_WEATHERED); // cassa bassa a fianco
    for(int dz=0;dz<=5;dz++)for(int dx=0;dx<=3;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
}
static void dunWeaponRack(int x,int z,bool alongZ){
    auto P=[&](int u,int v){ return alongZ?std::pair<int,int>{x+v,z+u}:std::pair<int,int>{x+u,z+v}; };
    for(int u=0;u<=8;u+=8){ auto p=P(u,0); dunBox(p.first,1,p.second,p.first,7,p.second,WOOD_DARK); }
    for(int u=0;u<=8;u++){ auto p=P(u,0); dunSet(p.first,7,p.second,WOOD); dunSet(p.first,2,p.second,WOOD); }
    for(int k=0;k<3;k++){ int u=2+k*2; auto p=P(u,1); // spada / ascia / lancia appoggiate
        if(k==0){ dunBox(p.first,3,p.second,p.first,8,p.second,IRON); dunSet(p.first,9,p.second,STONE_LIGHT);
                  auto q=P(u,0); dunSet(q.first,3,q.second,BRASS); dunSet(p.first,2,p.second,LEATHER); }
        else if(k==1){ dunBox(p.first,2,p.second,p.first,8,p.second,WOOD_DARK);
                  auto q=P(u+1,1); dunBox(q.first,6,q.second,q.first,8,q.second,IRON); }
        else { dunBox(p.first,2,p.second,p.first,9,p.second,WOOD);
               dunSet(p.first,10,p.second,BRASS); dunSet(p.first,11,p.second,IRON); } }
    for(int u=0;u<=8;u++)for(int v=0;v<=1;v++){ auto p=P(u,v); gDunBlocked[dunMapIdx(p.first,p.second)]=1; }
}
static void dunCoffin(int x,int z,bool alongZ,bool open){
    auto P=[&](int u,int v){ return alongZ?std::pair<int,int>{x+v,z+u}:std::pair<int,int>{x+u,z+v}; };
    for(int u=0;u<=7;u++){ int half=(u<2||u>5)?1:2; // sagoma bara: spalle larghe, piedi stretti
        for(int v=-half;v<=half;v++){ auto p=P(u,v+2);
            dunBox(p.first,1,p.second,p.first,2,p.second,WOOD_DARK);
            if(!open) dunSet(p.first,3,p.second,(v==0)?WOOD:WOOD_WEATHERED); } }
    if(open){ for(int u=2;u<=5;u++){ auto p=P(u,2); dunSet(p.first,3,p.second,PLASTER); } // ossa/scheletro
              auto h=P(1,2); dunBox(h.first,3,h.second,h.first,4,h.second,PLASTER);
              auto lid=P(4,6); dunBox(lid.first,1,lid.second,lid.first,5,lid.second,WOOD_DARK); } // coperchio appoggiato
    else { auto c1=P(2,2); dunSet(c1.first,4,c1.second,BRASS);
           auto c2=P(3,2); dunSet(c2.first,4,c2.second,BRASS);
           auto c3=P(2,1); dunSet(c3.first,4,c3.second,BRASS);
           auto c4=P(2,3); dunSet(c4.first,4,c4.second,BRASS); } // croce ottone
    for(int u=0;u<=7;u++)for(int v=0;v<=4;v++){ auto p=P(u,v); gDunBlocked[dunMapIdx(p.first,p.second)]=1; }
}
static void dunChains(int x,int z,int len,bool cage){
    for(int y=15;y>15-len;y--) dunSet(x,y,z,((y&1)?IRON:METAL_DARK)); // anelli alternati
    int by=15-len;
    dunSet(x,by,z,BRASS); // gancio
    if(cage){ // gabbia appesa con lanterna/ossa
        for(int dy=0;dy<=3;dy++)for(int dz=-1;dz<=1;dz++)for(int dx=-1;dx<=1;dx++)
            if(abs(dx)==1||abs(dz)==1) dunSet(x+dx,by-1-dy,z+dz,IRON);
        dunSet(x,by-2,z,LANTERN); dunBox(x-1,by-5,z-1,x+1,by-5,z+1,METAL_DARK);
        dunLight(x,by-1,z,Color{255,196,104,255},4.4f,1.1f,LIGHT_LANTERN);
    }
}
static void generateDungeon(uint32_t seed, int kind=0){
    gDunKind = kind; gDunGenCounter++;
    gDunGrid.assign((size_t)DUN_X*DUN_Y*DUN_Z,AIR);
    gDunCarved.assign((size_t)DUN_X*DUN_Z,0);
    gDunBlocked.assign((size_t)DUN_X*DUN_Z,0);
    gDunLights.clear(); gDunRooms.clear(); gDunEdges.clear(); gDunLoot.clear(); gDunDoorOpen=false;

    // ---- Generatore layout articolato (schizzo Leonardo) ----
    // Stanze rettangolari di dimensioni diverse e sfalsate, collegate da
    // corridoi a L anche lunghi: albero (rami/dead-end) + loop extra.
    // Deterministico da seed+kind: ogni ingresso/bioma ha la sua mappa.
    uint32_t rngState = seed ^ (0x9e3779b9u * (uint32_t)(kind+1));
    auto rnd=[&](){ rngState ^= rngState<<13; rngState ^= rngState>>17; rngState ^= rngState<<5;
                    return (rngState>>8) * (1.0f/16777216.0f); };
    auto rndi=[&](int lo,int hi){ return lo + (int)(rnd()*(float)(hi-lo+1)); };
    // Mappa larga e vuota: stanze lontane, gap grandi (void tra isole),
    // dimensioni/aspetti molto vari, forme L/T/croce. Niente griglia.
    const int targetRooms = (kind==1||kind==3) ? rndi(13,16) : rndi(14,17); // camere piu' grandi: meno, ma enormi
    for(int attempt=0; attempt<60000 && (int)gDunRooms.size()<targetRooms; attempt++){
        float relax = attempt>42000 ? 0.42f : (attempt>24000 ? 0.68f : 1.0f);
        int w,d; float aspect=rnd();
        // Night 29: camere ricalcolate ~1.7x (boss O28 celle + party 4 + AoE)
        if(aspect<0.16f){ w=rndi(58,82); d=rndi(26,34); }        // sala lunga
        else if(aspect<0.32f){ w=rndi(26,34); d=rndi(54,76); }   // sala verticale
        else if(aspect<0.55f){ w=rndi(24,32); d=rndi(22,30); }   // piccola (come media di prima)
        else if(aspect<0.85f){ w=rndi(36,50); d=rndi(32,44); }   // media
        else { w=rndi(54,70); d=rndi(46,60); }                   // grande / arena boss
        int x = rndi(5, DUN_X-6-w);
        int z = rndi(5, DUN_Z-6-d);
        int gap = (int)(rndi(26,40)*relax);
        bool ok=true;
        for(auto&r:gDunRooms){
            if(x-gap < r.x+r.w && x+w+gap > r.x && z-gap < r.z+r.d && z+d+gap > r.z) ok=false;
            int dcx=(x+w/2)-(r.x+r.w/2), dcz=(z+d/2)-(r.z+r.d/2);
            if(dcx*dcx+dcz*dcz < (int)(80*relax)*(int)(80*relax)) ok=false;
        }
        if(ok){
            float sh=rnd(); int shape = sh<0.34f?0:(sh<0.62f?1:(sh<0.86f?2:3));
            if(w<26||d<24) shape = (sh<0.6f?0:1); // piccole: niente T/croce strozzate
            gDunRooms.push_back(DunRoom{x,z,w,d,"Stanza",0,0,0,shape,rndi(0,3),0});
        }
    }
    const int nR=(int)gDunRooms.size();
    auto center=[&](int i){ return std::pair<int,int>{gDunRooms[i].x+gDunRooms[i].w/2,
                                                       gDunRooms[i].z+gDunRooms[i].d/2}; };
    auto dist2=[&](int a,int b){ auto A=center(a),B=center(b);
        float dx=(float)(A.first-B.first),dz=(float)(A.second-B.second); return dx*dx+dz*dz; };
    // Percorso corridoio squadrato tra centri: A* Manhattan con penalita'
    // di svolta (forme a L/Z come lo schizzo) che evita le stanze terze
    // allargate di meta' larghezza, cosi' lo scavo non apre varchi extra
    // e la porta del tesoro sigilla davvero l'unico ingresso.
    auto corridorPathDirect=[&](int ax,int az,int bx,int bz,int a,int b,bool horizFirst,int width=14){
        std::pair<int,int> A{ax,az},B{bx,bz};
        const int W=DUN_X,H=DUN_Z,N=W*H;
        auto idx=[&](int x,int z){return z*W+x;};
        std::vector<float> gscore(N,1e30f);
        std::vector<int> parent(N,-1), pdir(N,-1);
        std::vector<uint8_t> closed(N,0);
        using Node=std::tuple<float,int>;
        std::priority_queue<Node,std::vector<Node>,std::greater<Node>> open;
        int start=idx(A.first,A.second), goal=idx(B.first,B.second);
        gscore[start]=0; open.push({0.0f,start});
        const int dirs[4][2]={{1,0},{-1,0},{0,1},{0,-1}};
        const int orderH[4]={0,1,2,3}, orderV[4]={2,3,0,1};
        const int* order=horizFirst?orderH:orderV;
        int expand=width/2+1;
        auto blockedCell=[&](int x,int z){
            if(x<2||x>=W-2||z<2||z>=H-2) return true;
            for(int i=0;i<nR;i++){ if(i==a||i==b) continue; auto&r=gDunRooms[i];
                if(x>=r.x-expand&&x<r.x+r.w+expand&&z>=r.z-expand&&z<r.z+r.d+expand) return true; }
            return false;
        };
        while(!open.empty()){
            auto [f,cur]=open.top(); open.pop();
            if(closed[cur]) continue; closed[cur]=1;
            if(cur==goal) break;
            int cx=cur%W, cz=cur/W;
            for(int oi=0;oi<4;oi++){ int di=order[oi];
                int nx=cx+dirs[di][0], nz=cz+dirs[di][1];
                if(blockedCell(nx,nz)) continue;
                int ni=idx(nx,nz);
                if(closed[ni]) continue;
                float ng=gscore[cur]+1.0f+((pdir[cur]>=0&&pdir[cur]!=di)?1.1f:0.0f);
                if(ng<gscore[ni]){ gscore[ni]=ng; parent[ni]=cur; pdir[ni]=di;
                    float h=(float)(abs(nx-B.first)+abs(nz-B.second));
                    open.push({ng+h,ni}); }
            }
        }
        std::vector<std::pair<int,int>> path;
        if(parent[goal]>=0||goal==start){
            for(int cur=goal;cur>=0;cur=parent[cur]) path.push_back({cur%W,cur/W});
            std::reverse(path.begin(),path.end());
            return path;
        }
        int x=A.first,z=A.second; path.push_back({x,z});
        auto stepX=[&](){ while(x!=B.first){ x+=(B.first>x?1:-1); path.push_back({x,z}); } };
        auto stepZ=[&](){ while(z!=B.second){ z+=(B.second>z?1:-1); path.push_back({x,z}); } };
        if(horizFirst){ stepX(); stepZ(); } else { stepZ(); stepX(); }
        return path;
    };
    // Corridoi lunghi con gomiti veri: waypoint sfalsato a meta' percorso
    // (anche due per tratte lunghissime), come lo schizzo a mano.
    auto corridorPath=[&](int a,int b,bool horizFirst,int width=14){ // Night29: corridoio = camera piccola di prima
        auto A=center(a),B=center(b);
        int manhattan=abs(A.first-B.first)+abs(A.second-B.second);
        if(manhattan<100) return corridorPathDirect(A.first,A.second,B.first,B.second,a,b,horizFirst,width);
        int nWp = manhattan>210?2:1;
        std::vector<std::pair<int,int>> pts; pts.push_back(A);
        for(int i=1;i<=nWp;i++){
            float t=(float)i/(float)(nWp+1);
            int mx=(int)(A.first+(B.first-A.first)*t);
            int mz=(int)(A.second+(B.second-A.second)*t);
            float h=hash3D(a*7+i,b*13-i,29,seed);
            int off=(int)((h-0.5f)*2.0f*48.0f);
            if(abs(off)<24) off=(off<0?-1:1)*rndi(24,44);
            bool horizMain=abs(B.first-A.first)>=abs(B.second-A.second);
            int wx=horizMain?mx:mx+off, wz=horizMain?mz+off:mz;
            wx=std::max(14,std::min(DUN_X-15,wx)); wz=std::max(14,std::min(DUN_Z-15,wz));
            auto insideThird=[&](int px,int pz){
                for(int r2=0;r2<nR;r2++){ if(r2==a||r2==b) continue; auto&r=gDunRooms[r2];
                    if(px>=r.x-10&&px<r.x+r.w+10&&pz>=r.z-10&&pz<r.z+r.d+10) return true; }
                return false; };
            if(insideThird(wx,wz)){ int wx2=horizMain?mx:mx-off, wz2=horizMain?mz-off:mz;
                wx2=std::max(14,std::min(DUN_X-15,wx2)); wz2=std::max(14,std::min(DUN_Z-15,wz2));
                if(!insideThird(wx2,wz2)){wx=wx2;wz=wz2;} }
            pts.push_back({wx,wz});
        }
        pts.push_back(B);
        std::vector<std::pair<int,int>> full;
        for(size_t i=0;i+1<pts.size();i++){
            auto seg=corridorPathDirect(pts[i].first,pts[i].second,pts[i+1].first,pts[i+1].second,
                                        a,b,(i%2==0)?horizFirst:!horizFirst,width);
            for(size_t j=(i==0?0:1);j<seg.size();j++) full.push_back(seg[j]);
        }
        return full;
    };
    auto pathHitsRoom=[&](const std::vector<std::pair<int,int>>& path,int a,int b){
        for(auto&pt:path) for(int i=0;i<nR;i++){ if(i==a||i==b) continue; auto&r=gDunRooms[i];
            if(pt.first>=r.x-1&&pt.first<r.x+r.w+1&&pt.second>=r.z-1&&pt.second<r.z+r.d+1) return true; }
        return false;
    };
    // Albero di copertura minimo (Prim) con jitter: rami e dead-end naturali.
    std::vector<int> inTree(nR,0); inTree[0]=1;
    for(int added=1; added<nR; added++){
        float best=1e30f; int ba=-1,bb=-1;
        for(int a=0;a<nR;a++) if(inTree[a]) for(int b=0;b<nR;b++) if(!inTree[b]){
            float score=dist2(a,b)*(0.62f+0.76f*hash3D(a,b,7,seed));
            if(score<best){best=score;ba=a;bb=b;}
        }
        bool hf = hash3D(ba,bb,11,seed)<0.5f;
        if(pathHitsRoom(corridorPath(ba,bb,hf),ba,bb)) hf=!hf;
        int width = (added%3==0)?12:14; // mostri/bruti ci stanno e si incrociano
        gDunEdges.push_back(DunEdge{ba,bb,width,hf,false});
        inTree[bb]=1;
    }
    auto degree=[&](int i){ int dg=0; for(auto&e:gDunEdges) if(e.a==i||e.b==i) dg++; return dg; };
    // Ruoli: spawn a sud-ovest, altare il piu' lontano nel grafo,
    // tesoro dead-end lontano (niente loop su di lui: la porta deve servire).
    int spawnRoom=0; float spawnScore=-1e30f;
    for(int i=0;i<nR;i++){ auto c=center(i); float sc=(float)c.second*1.4f-(float)c.first;
        if(gDunRooms[i].w>=26&&gDunRooms[i].d>=24&&sc>spawnScore){spawnScore=sc;spawnRoom=i;} }
    std::vector<int> depth(nR,-1); depth[spawnRoom]=0;
    for(int iter=0;iter<nR;iter++) for(auto&e:gDunEdges){
        if(depth[e.a]>=0&&depth[e.b]<0) depth[e.b]=depth[e.a]+1;
        if(depth[e.b]>=0&&depth[e.a]<0) depth[e.a]=depth[e.b]+1;
    }
    int altarRoom=spawnRoom, treasureRoom=-1;
    for(int i=0;i<nR;i++) gDunRooms[i].depth=depth[i];
    // Arena boss: stanza lontana E grande (boss O28 + party + telegraph AoE)
    { float bestScore=-1e30f;
      for(int i=0;i<nR;i++){ if(i==spawnRoom) continue;
          float sc=(float)depth[i]*2600.0f+(float)(gDunRooms[i].w*gDunRooms[i].d);
          if(gDunRooms[i].w>=44&&gDunRooms[i].d>=38&&sc>bestScore){bestScore=sc;altarRoom=i;} }
      if(bestScore<0) for(int i=0;i<nR;i++){ if(i==spawnRoom) continue;
          float sc=(float)depth[i]*2600.0f+(float)(gDunRooms[i].w*gDunRooms[i].d);
          if(gDunRooms[i].w>=36&&gDunRooms[i].d>=32&&sc>bestScore){bestScore=sc;altarRoom=i;} }
      if(bestScore<0) for(int i=0;i<nR;i++)
          if(i!=spawnRoom&&depth[i]>=depth[altarRoom]) altarRoom=i; }
    float treasureScore=-1.0f;
    for(int i=0;i<nR;i++){ if(i==spawnRoom||i==altarRoom) continue;
        float sc=(degree(i)==1?100.0f:0.0f)+(float)depth[i]*7.0f+(float)sqrtf(dist2(i,spawnRoom))*0.22f;
        if(sc>treasureScore){treasureScore=sc;treasureRoom=i;} }
    // Loop extra: scorciatoie tra stanze vicine non gia' collegate.
    int loopsWanted=rndi(4,6), loopsAdded=0;
    std::vector<std::pair<float,std::pair<int,int>>> cand;
    for(int a=0;a<nR;a++) for(int b=a+1;b<nR;b++){
        bool linked=false; for(auto&e:gDunEdges) if((e.a==a&&e.b==b)||(e.a==b&&e.b==a)) linked=true;
        if(!linked&&a!=treasureRoom&&b!=treasureRoom) cand.push_back({fabsf(sqrtf(dist2(a,b))-122.0f),{a,b}});
    }
    std::sort(cand.begin(),cand.end());
    for(auto&cd:cand){ if(loopsAdded>=loopsWanted) break; int a=cd.second.first,b=cd.second.second;
        if(cd.first>96.0f) continue;
        if(degree(a)>=4||degree(b)>=4) continue;
        bool hf=hash3D(a,b,13,seed)<0.5f;
        if(pathHitsRoom(corridorPath(a,b,hf),a,b)){ hf=!hf;
            if(pathHitsRoom(corridorPath(a,b,hf),a,b)) continue; }
        gDunEdges.push_back(DunEdge{a,b,12,hf,true}); loopsAdded++;
    }
    // Corridoio piu' lungo = ponte principale (dressing castello/lanterne).
    int longestEdge=0; float longestLen=-1;
    for(int i=0;i<(int)gDunEdges.size();i++){ auto A=center(gDunEdges[i].a),B=center(gDunEdges[i].b);
        float len=(float)(abs(A.first-B.first)+abs(A.second-B.second));
        if(len>longestLen){longestLen=len;longestEdge=i;} }
    gDunEdges[longestEdge].width=18; // viale principale / ponte
    // Stanza pozza/fontana: grande, a meta' percorso.
    int poolRoom=-1; float poolScore=-1;
    for(int i=0;i<nR;i++){ if(i==spawnRoom||i==altarRoom||i==treasureRoom) continue;
        float sc=(float)(gDunRooms[i].w*gDunRooms[i].d)-fabsf((float)depth[i]-(float)depth[altarRoom]*0.5f)*46.0f;
        if(sc>poolScore){poolScore=sc;poolRoom=i;} }
    for(int i=0;i<nR;i++){
        gDunRooms[i].degree=degree(i);
        gDunRooms[i].role = i==spawnRoom?1:(i==altarRoom?2:(i==treasureRoom?3:(i==poolRoom?4:(degree(i)==1?5:0))));
    }
    // Eventi casuali da seed: ogni dungeon cambia contenuto, non solo forma.
    // 1 santuario, 2 imboscata, 3 mercante, 4 trappole, 5 segreto, 6 elite.
    for(int i=0;i<nR;i++){
        if(gDunRooms[i].role!=0 && gDunRooms[i].role!=5){ gDunRooms[i].event=0; continue; }
        float ev=hash3D(i,41,kind,seed);
        gDunRooms[i].event = ev<0.30f?0:(ev<0.46f?1:(ev<0.60f?2:(ev<0.72f?3:(ev<0.84f?4:(ev<0.94f?5:6)))));
    }
    // Stanze speciali rettangolari: portale, altare, porta tesoro puliti.
    gDunRooms[spawnRoom].shape=0; gDunRooms[altarRoom].shape=0; gDunRooms[treasureRoom].shape=0; gDunRooms[poolRoom].shape=0;
    static const char* names0[]={"Ingresso","Caverna cristalli","Sala lava","Cisterna","Altare","Tesoro","Cunicolo","Galleria","Antro","Camera buia","Vicolo cieco","Cripta","Sala segreta","Santuario","Mercato buio","Arena","Osservatorio","Deposito"};
    static const char* names1[]={"Radura","Bosco funghi","Stagno","Cascata","Albero antico","Tesoro","Sentiero","Claro","Sottobosco","Grotta verde","Vicolo cieco","Serra","Radura segreta","Santuario","Mercato verde","Arena","Albero madre","Deposito"};
    static const char* names2[]={"Ingresso","Vetta","Forgia","Lago ghiacciato","Altare roccia","Tesoro","Cunicolo","Galleria","Miniera","Camera fredda","Vicolo cieco","Fucina","Vena segreta","Santuario","Mercato roccia","Arena","Belvedere","Deposito"};
    static const char* names3[]={"Atrio Sky Citadel","Torri blu","Piazza cristallo","Grand Hall","Ponte e trono","Tesoro","Loggia","Galleria","Corte","Camera alta","Vicolo cieco","Cappella","Loggia segreta","Santuario","Mercato celeste","Arena","Osservatorio","Deposito"};
    static const char* names4[]={"Soglia","Clessidra","Sala echi","Specchio ore","Altare Tempo","Tesoro","Corridoio loop","Galleria antica","Camera sospesa","Relitto futuro","Vicolo cieco","Cripta sabbia","Stanza segreta","Santuario","Mercato relitti","Arena","Osservatorio","Deposito"};
    const char** names = kind==1?names1:(kind==2?names2:(kind==3?names3:(kind==4?names4:names0)));
    int nameIdx=6;
    for(int i=0;i<nR;i++){
        int role=gDunRooms[i].role;
        gDunRooms[i].name = role==1?names[0]:(role==2?names[4]:(role==3?names[5]:
                            (role==4?names[2]:(role==5?names[10]:names[std::min(nameIdx++,17)]))));
    }
    // Scavo stanze e corridoi.
    for(auto&r:gDunRooms) dunCarveRoom(r,seed);
    long corridorCells=0;
    for(auto&e:gDunEdges){
        auto path=corridorPath(e.a,e.b,e.horizFirst,e.width);
        corridorCells+=(long)path.size();
        for(auto&pt:path) dunCarveRect(pt.first-e.width/2,pt.second-e.width/2,e.width,e.width,seed);
    }
    auto roomCenter=[&](int i){ auto c=center(i); return Vector2{(float)c.first,(float)c.second}; };
    gDunSpawn=roomCenter(spawnRoom); gDunVault=roomCenter(treasureRoom);
    gDunAltar=roomCenter(altarRoom); gDunPool=roomCenter(poolRoom);
    { auto path=corridorPath(gDunEdges[longestEdge].a,gDunEdges[longestEdge].b,gDunEdges[longestEdge].horizFirst,gDunEdges[longestEdge].width);
      auto mid=path[path.size()/2]; gDunBridgeSpot={(float)mid.first,(float)mid.second}; }
    // Uscita: portale sulla parete nord della stanza spawn.
    { auto&r=gDunRooms[spawnRoom]; int cx=r.x+r.w/2;
      gDunExit={(float)cx,(float)(r.z+3)};
      gDunSpawn={(float)cx,(float)std::min(r.z+r.d-4,r.z+9)};
      for(int y=1;y<=11;y++)for(int x=cx-3;x<=cx+3;x++)
          dunSet(x,y,r.z+1,(x>=cx-1&&x<=cx+1&&y>=3&&y<=9)?(kind==1?MUSHROOM_GLOW:(kind==2?WINDOW_AMBER:PORTAL_CORE)):ROCK_DARK);
      for(int i=0;i<4;i++) dunBox(cx-3,1+i,r.z+2+i,cx+3,1+i,r.z+2+i,STONE_WORN);
      for(int dz=0;dz<=4;dz++)for(int dx=-3;dx<=3;dx++) gDunBlocked[dunMapIdx(cx+dx,r.z+1+dz)]=1;
      dunLight(cx,8,r.z+4,Color{176,112,255,255},5.0f,1.25f,LIGHT_PORTAL);
    }
    // Porta del tesoro: sigilla il perimetro della stanza lasciando solo
    // il canale del suo corridoio, con porta apribile sul canale. Cosi'
    // eventuali innesti di altri corridoi non creano bypass.
    { int ei=-1; for(int i=0;i<(int)gDunEdges.size();i++)
          if(gDunEdges[i].a==treasureRoom||gDunEdges[i].b==treasureRoom) ei=i;
      auto&e=gDunEdges[ei];
      // Stessa direzione dello scavo: A* inverso potrebbe scegliere altra via.
      auto path=corridorPath(e.a,e.b,e.horizFirst,e.width);
      if(e.a==treasureRoom) std::reverse(path.begin(),path.end());
      auto&r=gDunRooms[treasureRoom]; int entry=(int)path.size()-1;
      for(int i=0;i<(int)path.size();i++)
          if(path[i].first>=r.x&&path[i].first<r.x+r.w&&path[i].second>=r.z&&path[i].second<r.z+r.d){entry=i;break;}
      int di=std::max(1,entry-1);
      gDunDoorX=path[di].first; gDunDoorZ=path[di].second; gDunDoorSpan=e.width+2;
      gDunDoorHorizontal = path[entry].first==path[di].first; // ingresso verticale -> muro lungo X
      // Mura perimetrali su ogni altro varco verso l'esterno scavato.
      for(int z=r.z;z<r.z+r.d;z++)for(int x=r.x;x<r.x+r.w;x++){
          if(x!=r.x&&x!=r.x+r.w-1&&z!=r.z&&z!=r.z+r.d-1) continue;
          bool outsideCarved=false;
          const int dd[4][2]={{1,0},{-1,0},{0,1},{0,-1}};
          for(auto&d:dd){ int nx=x+d[0],nz=z+d[1];
              if(nx>=0&&nx<DUN_X&&nz>=0&&nz<DUN_Z&&
                 !(nx>=r.x&&nx<r.x+r.w&&nz>=r.z&&nz<r.z+r.d)&&gDunCarved[dunMapIdx(nx,nz)])
                  outsideCarved=true; }
          if(!outsideCarved) continue;
          int distEntry=abs(x-path[entry].first)+abs(z-path[entry].second);
          if(distEntry<=e.width/2+1) continue; // canale d'ingresso, chiuso dalla porta
          dunBox(x,1,z,x,8,z,STONE_BRICK);
          gDunBlocked[dunMapIdx(x,z)]=1;
      }
      for(int o=-gDunDoorSpan/2;o<=gDunDoorSpan/2;o++){
          int x=gDunDoorHorizontal?gDunDoorX+o:gDunDoorX;
          int z=gDunDoorHorizontal?gDunDoorZ:gDunDoorZ+o;
          dunBox(x,1,z,x,8,z,(o==0)?IRON:WOOD_DARK);
          if(x>=0&&x<DUN_X&&z>=0&&z<DUN_Z) gDunBlocked[dunMapIdx(x,z)]=1;
      }
      if(gDunDoorHorizontal) dunBox(gDunDoorX-3,9,gDunDoorZ,gDunDoorX+3,10,gDunDoorZ,kind==3?STONE_WORN:STONE_LIGHT);
      else dunBox(gDunDoorX,9,gDunDoorZ-3,gDunDoorX,10,gDunDoorZ+3,kind==3?STONE_WORN:STONE_LIGHT);
    }
    // Pareti cutaway: nord/est alte, sud/ovest basse per camera isometrica.
    for(int z=0;z<DUN_Z;z++)for(int x=0;x<DUN_X;x++){
        if(gDunCarved[dunMapIdx(x,z)]) continue;
        bool cN=z+1<DUN_Z&&gDunCarved[dunMapIdx(x,z+1)];
        bool cS=z>0&&gDunCarved[dunMapIdx(x,z-1)];
        bool cE=x+1<DUN_X&&gDunCarved[dunMapIdx(x+1,z)];
        bool cW=x>0&&gDunCarved[dunMapIdx(x-1,z)];
        if(!cN&&!cS&&!cE&&!cW) continue;
        int h=(cN||cE)?12:4;
        if((cN||cE)&&(cS||cW)) h=8;
        if(kind==1) h=(cN||cE)?8:3;
        if(kind==2) h=(cN||cE)?14:5;
        if(kind==3) h=(cN||cE)?12:4;
        h+= (hash3D(x,9,z,seed)<0.18f)?-2:0;
        for(int y=0;y<h;y++){
            if(dunGet(x,y,z)!=AIR) continue; // portale uscita gia' piazzato
            float hh=hash3D(x,y,z,seed+3u);
            uint8_t wm = kind==1 ? (y>5?(hh<0.65f?LEAVES:LEAVES_DARK):(hh<0.35f?BARK:MOSS)) :
                         kind==2 ? (hh<0.10f?ORE:(hh<0.48f?ROCK:(hh<0.78f?ROCK_DARK:CLIFF))) :
                         kind==3 ? (hh<0.16f?STONE_WORN:(hh<0.58f?STONE_BRICK:ROCK_DARK)) :
                         (hh<0.14f?MOSS:(hh<0.45f?STONE_BRICK:(hh<0.72f?ROCK:ROCK_DARK)));
            dunSet(x,y,z,wm);
        }
        if(h>=8) dunSet(x,h,z,kind==1?LEAVES_LIGHT:(kind==2?SNOW:(kind==3?CLOTH_BLUE:STONE_LIGHT)));
    }
    // Basamento attorno a stanze/corridoi: isola solida, niente buchi.
    for(int z=0;z<DUN_Z;z++)for(int x=0;x<DUN_X;x++){
        if(gDunCarved[dunMapIdx(x,z)]) continue;
        bool near=false;
        for(int dz=-4;dz<=4&&!near;dz++)for(int dx=-4;dx<=4;dx++){
            int nx=x+dx,nz=z+dz;
            if(nx>=0&&nx<DUN_X&&nz>=0&&nz<DUN_Z&&gDunCarved[dunMapIdx(nx,nz)]){near=true;break;}
        }
        if(near) for(int y=0;y<3;y++) if(dunGet(x,y,z)==AIR)
            dunSet(x,y,z,kind==1?(y==2?GRASS_DARK:PATH_DIRT):(kind==3?METAL_DARK:ROCK_DARK));
    }
    // Punti da non ostruire: bocche dei corridoi, spawn, uscita, porta.
    std::vector<std::pair<int,int>> keepClear;
    keepClear.push_back({(int)gDunSpawn.x,(int)gDunSpawn.y});
    keepClear.push_back({(int)gDunExit.x,(int)gDunExit.y});
    keepClear.push_back({gDunDoorX,gDunDoorZ});
    for(auto&e:gDunEdges){ auto path=corridorPath(e.a,e.b,e.horizFirst);
        for(size_t i=0;i<path.size();i+=3) keepClear.push_back(path[i]); }
    auto clearOf=[&](int x,int z,int rad){
        for(auto&pt:keepClear){ int dx=x-pt.first,dz=z-pt.second;
            if(dx*dx+dz*dz<rad*rad) return false; }
        return true;
    };
    auto freeCell=[&](int x,int z){
        return x>1&&x<DUN_X-2&&z>1&&z<DUN_Z-2&&gDunCarved[dunMapIdx(x,z)]&&
               !gDunBlocked[dunMapIdx(x,z)]&&dunGet(x,1,z)==AIR;
    };
    // Pilastri agli angoli delle stanze grandi.
    for(auto&r:gDunRooms){ if(r.w<26||r.d<24) continue;
        const int px[4]={r.x+2,r.x+r.w-3,r.x+2,r.x+r.w-3};
        const int pz[4]={r.z+2,r.z+2,r.z+r.d-3,r.z+r.d-3};
        for(int i=0;i<4;i++){ if(!clearOf(px[i],pz[i],6)) continue;
            dunBox(px[i],1,pz[i],px[i]+1,11,pz[i]+1,kind==1?BARK:(kind==2?ROCK_DARK:STONE_BRICK));
            dunBox(px[i]-1,11,pz[i]-1,px[i]+2,12,pz[i]+2,
                kind==1?LEAVES:(kind==2?SNOW:(kind==3?CLOTH_BLUE:STONE_LIGHT)));
            gDunBlocked[dunMapIdx(px[i],pz[i])]=1; gDunBlocked[dunMapIdx(px[i]+1,pz[i]+1)]=1; }
    }
    // Pozza/fontana nella stanza dedicata, con ponte/passerella centrale.
    { auto&r=gDunRooms[poolRoom]; auto c=center(poolRoom);
      int rx=std::max(4,r.w/3), rz=std::max(3,r.d/3);
      for(int z=c.second-rz;z<=c.second+rz;z++)for(int x=c.first-rx;x<=c.first+rx;x++){
          float e=((float)(x-c.first)/rx)*((float)(x-c.first)/rx)+((float)(z-c.second)/rz)*((float)(z-c.second)/rz);
          if(e<1.0f&&gDunCarved[dunMapIdx(x,z)]&&clearOf(x,z,3)){
              dunSet(x,0,z,(kind==1||kind==3)?WATER_DEEP:LAVA); gDunBlocked[dunMapIdx(x,z)]=1; }
      }
      bool horiz=r.w>=r.d;
      if(horiz) for(int x=c.first-rx-2;x<=c.first+rx+2;x++)for(int z=c.second-2;z<=c.second+2;z++){
          dunSet(x,1,z,kind==3?((x%3==0)?BRASS:STONE_WORN):((x%3==0)?WOOD_DARK:WOOD));
          gDunBlocked[dunMapIdx(x,z)]=0; }
      else for(int z=c.second-rz-2;z<=c.second+rz+2;z++)for(int x=c.first-2;x<=c.first+2;x++){
          dunSet(x,1,z,kind==3?((z%3==0)?BRASS:STONE_WORN):((z%3==0)?WOOD_DARK:WOOD));
          gDunBlocked[dunMapIdx(x,z)]=0; }
      dunLight(c.first,5,c.second,kind==1?Color{96,230,196,255}:(kind==3?Color{170,220,255,255}:Color{255,116,48,255}),
               6.0f,1.35f,kind==0||kind==2?LIGHT_LAVA:LIGHT_CRYSTAL_CYAN);
    }
    // Altare nella stanza piu' lontana.
    { auto c=center(altarRoom);
      dunBox(c.first-5,1,c.second-3,c.first+5,2,c.second+3,STONE_BRICK);
      dunBox(c.first-3,3,c.second-1,c.first+3,3,c.second+1,kind==3?STONE_WORN:STONE_LIGHT);
      for(int dz=-3;dz<=3;dz++)for(int dx=-5;dx<=5;dx++) gDunBlocked[dunMapIdx(c.first+dx,c.second+dz)]=1;
      dunCrystal(c.first,c.second,true,8);
      dunLight(c.first,11,c.second,Color{255,226,160,255},7.0f,1.2f,LIGHT_WINDOW);
    }
    // Torciere: angoli stanza + meta' dei corridoi lunghi.
    for(int i=0;i<nR;i++){ auto&r=gDunRooms[i];
        const int tx[2]={r.x+3,r.x+r.w-4}; const int tz[2]={r.z+3,r.z+r.d-4};
        for(int k=0;k<2;k++){ int x=tx[k],z=tz[(i+k)%2];
            if(freeCell(x,z)&&clearOf(x,z,5)) dunTorch(x,z); }
    }
    for(auto&e:gDunEdges){ auto path=corridorPath(e.a,e.b,e.horizFirst);
        if(path.size()>26){ auto mid=path[path.size()/2];
            int x=mid.first+e.width/2, z=mid.second;
            if(freeCell(x,z)) dunTorch(x,z); } }
    // Cristalli sparsi nelle stanze non speciali.
    for(int i=0;i<nR;i++){ if(gDunRooms[i].role==1||gDunRooms[i].role==3) continue;
        auto&r=gDunRooms[i]; int x=r.x+4+(int)(hash3D(i,3,1,seed)*(float)std::max(1,r.w-8));
        int z=r.z+4+(int)(hash3D(i,4,1,seed)*(float)std::max(1,r.d-8));
        if(freeCell(x,z)&&clearOf(x,z,6)) dunCrystal(x,z,i%2==0,5+(i%3)); }
    // Loot: dead-end, tesoro (2 casse) e qualche stanza laterale.
    auto placeChestIn=[&](int ri){
        auto&r=gDunRooms[ri];
        std::vector<std::pair<int,int>> cand={
            {r.x+2,r.z+2},{r.x+r.w-6,r.z+2},{r.x+2,r.z+r.d-5},
            {r.x+r.w-6,r.z+r.d-5},{r.x+r.w/2-2,r.z+2},{r.x+r.w/2-2,r.z+r.d-5}};
        for(int z=r.z+2;z<r.z+r.d-4;z+=3)for(int x=r.x+2;x<r.x+r.w-5;x+=3) cand.push_back({x,z});
        for(auto&cd:cand){ bool ok=true;
            for(int dz=0;dz<=3&&ok;dz++)for(int dx=0;dx<=3;dx++)
                if(!freeCell(cd.first+dx,cd.second+dz)||!clearOf(cd.first+dx,cd.second+dz,3)) ok=false;
            if(ok){ dunChest(cd.first,cd.second); return true; } }
        return false;
    };
    for(int i=0;i<nR;i++) if(gDunRooms[i].role==5) placeChestIn(i);
    placeChestIn(treasureRoom); placeChestIn(treasureRoom);
    for(int i=0;i<nR&&(int)gDunLoot.size()<7;i++)
        if(gDunRooms[i].role==0&&hash3D(i,8,2,seed)<0.55f) placeChestIn(i);
    for(int pass=0;pass<3&&(int)gDunLoot.size()<6;pass++)
        for(int i=0;i<nR&&(int)gDunLoot.size()<6;i++)
            if(i!=spawnRoom) placeChestIn(i);
    // Barili/casse bloccanti agli angoli.
    for(int i=0;i<nR;i+=3){ auto&r=gDunRooms[i]; int x=r.x+r.w-5,z=r.z+2;
        if(freeCell(x,z)&&clearOf(x,z,6)){ dunBox(x,1,z,x+2,3,z+2,WOOD);
            for(int dz=0;dz<=2;dz++)for(int dx=0;dx<=2;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1; } }

    // Night 30: arredi lungo le pareti delle camere grandi (casse/armi/bare)
    // + catene/gabbie appese sui corridoi larghi. Mai al centro o alle bocche.
    int propsPlaced=0;
    for(int i=0;i<nR;i++){ auto&r=gDunRooms[i];
        int want=(r.w*r.d>1800)?4:3;
        for(int k=0;k<want;k++) for(int attempt=0;attempt<10;attempt++){
            float h1=hash3D(i*3+k+attempt*7,17,kind,seed), h2=hash3D(i*5+k+attempt*11,23,kind,seed);
            int side=(int)(h1*4.0f)%4;
            int px=r.x+3+(int)(h2*(float)std::max(1,r.w-14));
            int pz=r.z+3+(int)(h1*(float)std::max(1,r.d-14));
            if(side==0) pz=r.z+3; else if(side==1) pz=r.z+r.d-9;
            else if(side==2) px=r.x+3; else px=r.x+r.w-12;
            bool alongZ=(side>=2);
            bool ok=true;
            for(int dz=0;dz<7&&ok;dz++)for(int dx=0;dx<10&&ok;dx++)
                if(!freeCell(px+dx,pz+dz)||!clearOf(px+dx,pz+dz,8)) ok=false;
            if(!ok) continue;
            int type=(i+k)%3;
            if(type==0) dunCrateStack(px,pz);
            else if(type==1) dunWeaponRack(px,pz,alongZ);
            else dunCoffin(px,pz,alongZ,hash3D(i,k,31,seed)<0.4f);
            propsPlaced++; break;
        }
        // catene agli angoli alti della camera
        if(r.w>=30&&r.d>=26){ dunChains(r.x+5,r.z+5,5+(i%4),i%3==0);
                               dunChains(r.x+r.w-6,r.z+r.d-6,4+(i%5),false); }
    }
    for(auto&e:gDunEdges){ auto path=corridorPath(e.a,e.b,e.horizFirst,e.width);
        for(size_t s=18;s+8<path.size();s+=30){ auto pt=path[s];
            dunChains(pt.first-e.width/2+2,pt.second,6+(int)(s%4),s%60<30);
            dunChains(pt.first+e.width/2-2,pt.second,5+(int)(s%3),false); } }

    // Dressing eventi casuali (placeholder gameplay leggibili in mappa).
    for(int i=0;i<nR;i++){
        int ev=gDunRooms[i].event; if(ev==0) continue;
        auto c=center(i); int x=c.first, z=c.second;
        if(!freeCell(x,z)||!clearOf(x,z,7)) continue;
        if(ev==1){ dunCrystal(x,z,false,6); }
        else if(ev==2){ dunBox(x-2,1,z-1,x+2,2,z+1,WOOD_DARK); dunSet(x,3,z,EMBER);
            for(int dz=-1;dz<=1;dz++)for(int dx=-2;dx<=2;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
            dunLight(x,5,z,Color{255,92,64,255},5.0f,1.15f,LIGHT_LANTERN); }
        else if(ev==3){ dunBox(x-3,1,z,x+3,2,z+2,WOOD); dunBox(x-3,6,z,x+3,6,z+2,kind==3?BANNER_PURPLE:CLOTH_BLUE);
            for(int dz=0;dz<=2;dz++)for(int dx=-3;dx<=3;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
            dunLight(x,5,z+1,Color{255,214,140,255},5.2f,1.15f,LIGHT_WINDOW); }
        else if(ev==4){ for(int dz=-3;dz<=3;dz+=2)for(int dx=-3;dx<=3;dx+=2)
                if(freeCell(x+dx,z+dz)) dunSet(x+dx,1,z+dz,((dx+dz)%4==0)?EMBER:IRON);
            dunLight(x,4,z,Color{255,120,70,255},4.6f,0.9f,LIGHT_LAVA); }
        else if(ev==5){ dunCrystal(x,z,true,5); }
        else if(ev==6){ dunBox(x-1,1,z-1,x+1,9,z+1,ROCK_DARK); dunSet(x,10,z,CRYSTAL_PURPLE);
            for(int dz=-1;dz<=1;dz++)for(int dx=-1;dx<=1;dx++) gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
            dunLight(x,11,z,Color{190,120,255,255},6.0f,1.25f,LIGHT_CRYSTAL_PURPLE); }
    }
    // ---- Ambientazione bioma, relativa alle stanze generate ----
    if (kind==1) {
        for(int i=0;i<nR;i++){ auto&r=gDunRooms[i]; if(i==spawnRoom) continue;
            int tx=r.x+4, tz=r.z+4;
            if(clearOf(tx,tz,8)&&freeCell(tx,tz)){
                dunBox(tx,1,tz,tx+1,10,tz+1,BARK);
                for(int y=8;y<=13;y++){int rad=y>11?3:4;
                  for(int dz=-rad;dz<=rad;dz++)for(int dx=-rad;dx<=rad;dx++)
                    if(dx*dx+dz*dz<=rad*rad && hash3D(tx+dx,y,tz+dz,seed)>0.16f)
                      dunSet(tx+dx,y,tz+dz,(dx+dz+y)%3?LEAVES:LEAVES_LIGHT);}
                gDunBlocked[dunMapIdx(tx,tz)]=1; }
            int mx=r.x+r.w-5, mz=r.z+r.d-5;
            if(clearOf(mx,mz,6)&&freeCell(mx,mz)){
                dunBox(mx,1,mz,mx,3,mz,PLASTER);
                dunBox(mx-1,4,mz-1,mx+1,5,mz+1,MUSHROOM_GLOW);
                gDunBlocked[dunMapIdx(mx,mz)]=1;
                dunLight(mx,6,mz,Color{110,240,205,255},4.2f,1.0f,LIGHT_CRYSTAL_CYAN); }
        }
        for(int i=0;i<320;i++){int x=4+(int)(hash3D(i,1,7,seed)*(DUN_X-8)),z=4+(int)(hash3D(i,2,7,seed)*(DUN_Z-8));
            if(freeCell(x,z)) dunSet(x,1,z,i%5==0?FLOWER_PINK:(i%3==0?FLOWER_YELLOW:GRASS_TUFT));}
    } else if (kind==2) {
        for(int i=0;i<nR;i++){ auto&r=gDunRooms[i]; if(i==spawnRoom) continue;
            int tx=r.x+4, tz=r.z+4;
            if(clearOf(tx,tz,7)&&freeCell(tx,tz)){
                for(int y=1;y<=12;y++){int rad=y>8?0:(y>4?1:2);
                    for(int dz=-rad;dz<=rad;dz++)for(int dx=-rad;dx<=rad;dx++)
                      if(abs(dx)+abs(dz)<=rad) dunSet(tx+dx,y,tz+dz,y>9?SNOW:(y%4==0?ORE:ROCK));}
                gDunBlocked[dunMapIdx(tx,tz)]=1; }
            int bx=r.x+r.w-5, bz=r.z+r.d-5;
            if(clearOf(bx,bz,6)&&freeCell(bx,bz)){
                dunBox(bx-1,1,bz-1,bx+1,2,bz+1,IRON);
                dunSet(bx,3,bz,EMBER);dunSet(bx,4,bz,LANTERN);
                gDunBlocked[dunMapIdx(bx,bz)]=1;
                dunLight(bx,5,bz,Color{255,166,76,255},4.8f,1.2f,LIGHT_LANTERN); }
            if(r.w>=20) for(int x=r.x+4;x<r.x+r.w-6;x+=8){
                dunBox(x,1,r.z+1,x,9,r.z+1,WOOD_DARK);dunBox(x,9,r.z+1,x+5,10,r.z+1,WOOD); }
        }
        for(int i=0;i<260;i++){int x=4+(int)(hash3D(i,3,9,seed)*(DUN_X-8)),z=4+(int)(hash3D(i,4,9,seed)*(DUN_Z-8));
            if(freeCell(x,z)) dunSet(x,1,z,i%4==0?ORE:(i%3==0?SNOW:ROCK));}
    } else if (kind==3) {
        // Castello nel void cupo: torri blu/oro, stendardi animati lenti,
        // piazza cristallo, Grand Hall con statue, cascate, nuvole a lastre.
        auto banner=[&](int x,int z,int topY,int len,bool alongZ){
            for(int i=-2;i<=2;i++) dunSet(alongZ?x:x+i,topY+1,alongZ?z+i:z,BRASS);
            for(int y=topY;y>topY-len;y--){
                int taper=(y==topY-len+1)?0:1;
                for(int i=-taper;i<=taper;i++){
                    uint8_t m=(abs(i)==1||y==topY)?BANNER_GOLD:BANNER_PURPLE;
                    dunSet(alongZ?x:x+i,y,alongZ?z+i:z,m);
                }
            }
        };
        auto lanternPost=[&](int x,int z,int baseY){
            dunBox(x,baseY,z,x,baseY+4,z,IRON);
            dunSet(x,baseY+5,z,LANTERN); dunSet(x,baseY+6,z,BRASS);
            dunLight(x,baseY+6,z,Color{255,196,104,255},4.8f,1.2f,LIGHT_LANTERN);
        };
        auto voidTree=[&](int x,int z,bool pink){
            dunBox(x,1,z,x+1,7,z+1,BARK);
            gDunBlocked[dunMapIdx(x,z)]=1;
            for(int y=6;y<=11;y++){int rad=(y>9)?3:4;
                for(int dz=-rad;dz<=rad;dz++)for(int dx=-rad;dx<=rad;dx++){
                    if(dx*dx+dz*dz>rad*rad)continue;
                    if(hash3D(x+dx,y,z+dz,seed+991u)<0.14f)continue;
                    uint8_t m=pink?((dx+dz+y)%3?LEAVES_VOID_PINK:LEAVES_PINK_DARK)
                                  :((dx+dz+y)%3?LEAVES_VOID:LEAVES_DARK);
                    dunSet(x+dx,y,z+dz,m);
                }}
        };
        auto statue=[&](int x,int z){
            dunBox(x-1,1,z-1,x+1,2,z+1,STONE_BRICK);
            dunBox(x-1,3,z,x+1,6,z,STONE_WORN);
            dunBox(x-1,7,z,x+1,10,z,ROCK_DARK);
            dunSet(x,11,z,STONE_WORN);
            dunBox(x-1,12,z,x+1,12,z,BRASS);
            dunBox(x-2,6,z,x-2,10,z,ROCK_DARK);
            dunBox(x+2,4,z,x+2,12,z,IRON);
            dunSet(x+2,13,z,BRASS);
            dunSet(x,9,z-1,CRYSTAL_CYAN);
            for(int dz=-1;dz<=1;dz++)for(int dx=-2;dx<=2;dx++)
                gDunBlocked[dunMapIdx(x+dx,z+dz)]=1;
        };
        auto waterfall=[&](int x,int z,int topY,int width,bool alongZ){
            for(int y=0;y<=topY;y++)for(int i=0;i<width;i++){
                if(hash3D(x+i,y,z,seed+733u)<0.10f)continue;
                dunSet(alongZ?x:x+i,y,alongZ?z+i:z,WATERFALL);
            }
            for(int i=-1;i<=width;i++)
                dunSet(alongZ?x-1:x+i,0,alongZ?z+i:z+1,WATER_FOAM);
            dunLight(x,topY/2,z,Color{120,210,255,255},4.4f,0.8f,LIGHT_CRYSTAL_CYAN);
        };
        // Torri agli angoli di alcune stanze.
        for(int i=0;i<nR;i++){ auto&r=gDunRooms[i];
            if(i==poolRoom||r.w<15||r.d<13) continue;
            int tx=(i%2==0)?r.x+4:r.x+r.w-5;
            int tz=(i%3==0)?r.z+r.d-5:r.z+4;
            if(!clearOf(tx,tz,9)||!freeCell(tx,tz)) continue;
            dunBox(tx-2,1,tz-2,tx+2,12,tz+2,STONE_BRICK);
            dunBox(tx-2,1,tz-2,tx+2,3,tz+2,STONE_WORN);
            dunBox(tx-3,12,tz-3,tx+3,13,tz+3,STONE_WORN);
            for(int k=-3;k<=3;k+=2){dunSet(tx+k,14,tz-3,STONE_WORN);dunSet(tx+k,14,tz+3,STONE_WORN);}
            dunBox(tx-2,14,tz-2,tx+2,15,tz+2,CLOTH_BLUE);
            dunBox(tx-1,16,tz-1,tx+1,17,tz+1,CLOTH_BLUE);
            dunSet(tx,18,tz,CLOTH_BLUE); dunSet(tx,19,tz,BRASS); dunSet(tx,20,tz,BRASS);
            dunSet(tx,8,tz-3,WINDOW_AMBER); dunSet(tx,5,tz-3,WINDOW_CORE);
            dunSet(tx-3,7,tz,WINDOW_AMBER);
            banner(tx,tz-3,11,6,false);
            for(int dz=-2;dz<=2;dz++)for(int dx=-2;dx<=2;dx++) gDunBlocked[dunMapIdx(tx+dx,tz+dz)]=1;
            dunLight(tx,9,tz-4,Color{255,205,120,255},4.8f,1.1f,LIGHT_WINDOW);
        }
        // Merli, finestre e stendardi sulle pareti nord di ogni stanza.
        for(auto&r:gDunRooms){
            for(int x=r.x+2;x<r.x+r.w-2;x+=4) dunSet(x,13,r.z+1,STONE_WORN);
            for(int x=r.x+6;x<r.x+r.w-4;x+=12) banner(x,r.z+2,11,6,false);
            for(int x=r.x+5;x<r.x+r.w-3;x+=10) dunSet(x,6,r.z+1,WINDOW_CORE);
        }
        // Ponte sul corridoio piu' lungo: parapetti, lanterne, stendardi.
        { auto&e=gDunEdges[longestEdge]; auto path=corridorPath(e.a,e.b,e.horizFirst);
          for(size_t i=6;i+6<path.size();i+=7){
              int x=path[i].first,z=path[i].second;
              bool horiz = path[i].second==path[i-1].second;
              int ox=horiz?0:3, oz=horiz?3:0;
              if(freeCell(x+ox,z+oz)){ dunBox(x+ox,1,z+oz,x+ox,3,z+oz,STONE_BRICK);
                  gDunBlocked[dunMapIdx(x+ox,z+oz)]=1; lanternPost(x+ox,z+oz,4); }
              if(freeCell(x-ox,z-oz)){ dunBox(x-ox,1,z-oz,x-ox,3,z-oz,STONE_BRICK);
                  gDunBlocked[dunMapIdx(x-ox,z-oz)]=1; banner(x-ox,z-oz,3,3,!horiz); }
          } }
        // Piazza cristallo nella stanza pozza: fontana al posto dell'acqua.
        { auto c=center(poolRoom);
          for(int dz=-7;dz<=7;dz++)for(int dx=-7;dx<=7;dx++){
              int dd=dx*dx+dz*dz;
              if(dd<=49&&dd>=30&&gDunCarved[dunMapIdx(c.first+dx,c.second+dz)])
                  dunSet(c.first+dx,1,c.second+dz,BRASS);
          }
          dunCrystal(c.first,c.second,false,11);
        }
        // Grand Hall: portale viola sulla parete nord della stanza altare.
        { auto&r=gDunRooms[altarRoom]; int cx=r.x+r.w/2;
          for(int y=2;y<=15;y++)for(int x=cx-5;x<=cx+5;x++){
              bool core=(x>=cx-2&&x<=cx+2&&y>=4&&y<=13);
              bool arch=(y>=14&&abs(x-cx)>(15-y)*2);
              if(arch)continue;
              dunSet(x,y,r.z+1,core?PORTAL_CORE:((x==cx-5||x==cx+5||y==15)?BRASS:STONE_BRICK));
          }
          if(r.w>=21&&clearOf(cx-8,r.z+6,6)) statue(cx-8,r.z+6);
          if(r.w>=21&&clearOf(cx+8,r.z+6,6)) statue(cx+8,r.z+6);
          banner(cx-7,r.z+2,12,7,false); banner(cx+7,r.z+2,12,7,false);
          dunLight(cx,10,r.z+4,Color{190,120,255,255},6.5f,1.35f,LIGHT_PORTAL);
        }
        // Alberi nelle corti.
        for(int i=0;i<nR;i++){ auto&r=gDunRooms[i]; if(i==poolRoom) continue;
            int tx=r.x+r.w-6, tz=r.z+5;
            if(clearOf(tx,tz,8)&&freeCell(tx,tz)) voidTree(tx,tz,i%2==0); }
        for(int i=0;i<300;i++){int x=4+(int)(hash3D(i,8,3,seed)*(DUN_X-8)),z=4+(int)(hash3D(i,9,3,seed)*(DUN_Z-8));
            if(freeCell(x,z)) dunSet(x,1,z,i%6==0?FLOWER_PINK:(i%4==0?FLOWER_PURPLE:GRASS_TUFT));}
        // Cascate dai bordi esterni delle stanze estreme.
        { int north=0,south=0,east=0,west=0;
          for(int i=0;i<nR;i++){ if(gDunRooms[i].z<gDunRooms[north].z)north=i;
              if(gDunRooms[i].z+gDunRooms[i].d>gDunRooms[south].z+gDunRooms[south].d)south=i;
              if(gDunRooms[i].x+gDunRooms[i].w>gDunRooms[east].x+gDunRooms[east].w)east=i;
              if(gDunRooms[i].x<gDunRooms[west].x)west=i; }
          auto cn=center(north); waterfall(cn.first-2,gDunRooms[north].z-3,10,4,false);
          auto cs=center(south); waterfall(cs.first-2,gDunRooms[south].z+gDunRooms[south].d+2,9,5,false);
          auto ce=center(east);  waterfall(gDunRooms[east].x+gDunRooms[east].w+2,ce.second-2,11,4,true);
          auto cw=center(west);  waterfall(gDunRooms[west].x-3,cw.second-2,9,4,true);
        }
        // Nuvole corpose a lastre squadrate, solo perimetro dell'isola.
        int bbX0=DUN_X,bbX1=0,bbZ0=DUN_Z,bbZ1=0;
        for(int z=0;z<DUN_Z;z++)for(int x=0;x<DUN_X;x++) if(gDunCarved[dunMapIdx(x,z)]){
            bbX0=std::min(bbX0,x);bbX1=std::max(bbX1,x);bbZ0=std::min(bbZ0,z);bbZ1=std::max(bbZ1,z); }
        for(int z=0;z<DUN_Z;z+=4)for(int x=0;x<DUN_X;x+=4){
            float hh=hash3D(x/4,5,z/4,seed+555u);
            float h2=hash3D(x/4,6,z/4,seed+556u);
            int w=(h2>0.45f)?8:6;
            int d=(h2<0.35f||h2>0.82f)?6:4;
            bool overlaps=false, near=false, blocked=false;
            for(int zz=z-4;zz<z+d+4;zz++)for(int xx=x-4;xx<x+w+4;xx++){
                if(xx<0||xx>=DUN_X||zz<0||zz>=DUN_Z) continue;
                if(gDunCarved[dunMapIdx(xx,zz)]){
                    near=true;
                    if(xx>=x&&xx<x+w&&zz>=z&&zz<z+d) overlaps=true;
                }
            }
            for(int zz=z;zz<z+d&&!blocked;zz++)for(int xx=x;xx<x+w;xx++)
                for(int y=0;y<=3;y++){
                    uint8_t id=dunGet(xx,y,zz);
                    if(id==WATERFALL||id==WATER_FOAM) blocked=true;
                }
            if(overlaps||blocked) continue;
            int ccx=x+w/2, ccz=z+d/2;
            if(near&&ccx>=bbX0&&ccx<=bbX1&&ccz>=bbZ0&&ccz<=bbZ1) continue;
            bool near2=false;
            for(int zz=z-2;zz<z+d+2&&!near2;zz++)for(int xx=x-2;xx<x+w+2;xx++)
                if(xx>=0&&xx<DUN_X&&zz>=0&&zz<DUN_Z&&gDunCarved[dunMapIdx(xx,zz)]) near2=true;
            if(near&&near2&&hh>0.20f){
                dunBox(x,0,z,x+w-1,1,z+d-1,CLOUD_SOFT);
                if(hh>0.48f) dunBox(x+1,2,z+1,x+w-2,2,z+d-2,CLOUD_SOFT);
                if(hh>0.78f) dunBox(x+2,3,z+1,x+w-3,3,z+d-2,CLOUD_SOFT);
                if(h2>0.62f) dunBox(x+w,0,z+1,x+w+1,1,z+d-2,CLOUD_SOFT);
            } else if(!near&&hh>0.985f){
                dunBox(x+1,1,z+1,x+w-2,2,z+d-2,ROCK_DARK);
                dunBox(x,3,z,x+w-1,4,z+d-1,CLOUD_SOFT);
            }
        }
    }
    // BFS validazione: porta chiusa = tesoro sigillato, resto raggiungibile.
    auto bfs=[&](bool doorOpen){
        std::vector<uint8_t> vis((size_t)DUN_X*DUN_Z,0); std::vector<int> q;
        int sx=(int)gDunSpawn.x,sz=(int)gDunSpawn.y;
        vis[dunMapIdx(sx,sz)]=1;q.push_back(sx*DUN_Z+sz);
        size_t head=0; const int dxs[4]={1,-1,0,0},dzs[4]={0,0,1,-1};
        while(head<q.size()){int c=q[head++],x=c/DUN_Z,z=c%DUN_Z;
            for(int dd=0;dd<4;dd++){int nx=x+dxs[dd],nz=z+dzs[dd];
                if(nx<1||nx>=DUN_X-1||nz<1||nz>=DUN_Z-1)continue;
                size_t ii=dunMapIdx(nx,nz);
                bool isDoor = gDunDoorHorizontal ? (nz==gDunDoorZ&&abs(nx-gDunDoorX)<=gDunDoorSpan/2)
                                                 : (nx==gDunDoorX&&abs(nz-gDunDoorZ)<=gDunDoorSpan/2);
                if(vis[ii]||!gDunCarved[ii]||(gDunBlocked[ii]&&!(doorOpen&&isDoor)))continue;
                vis[ii]=1;q.push_back(nx*DUN_Z+nz);}}
        return vis;
    };
    auto visClosed=bfs(false), visOpen=bfs(true);
    int reachClosed=0,reachOpen=0,unreachNonTreasure=0,unreachOpen=0,deadEnds=0;
    auto&tr=gDunRooms[treasureRoom];
    for(int z=0;z<DUN_Z;z++)for(int x=0;x<DUN_X;x++){ size_t ii=dunMapIdx(x,z);
        if(visClosed[ii])reachClosed++;
        if(visOpen[ii])reachOpen++;
        bool inTreasure=x>=tr.x&&x<tr.x+tr.w&&z>=tr.z&&z<tr.z+tr.d;
        if(gDunCarved[ii]&&!gDunBlocked[ii]&&visOpen[ii]&&!visClosed[ii]&&!inTreasure) unreachNonTreasure++;
        if(gDunCarved[ii]&&!gDunBlocked[ii]&&!visOpen[ii]) unreachOpen++;
    }
    for(auto&r:gDunRooms) if(r.degree==1) deadEnds++;
    printf("DUNGEON_PROPS placed=%d rooms=%d\n",propsPlaced,nR);
    printf("DUNGEON kind=%d name=%s seed=%u grid=%dx%d rooms=%d edges=%d loops=%d deadends=%d corridorCells=%ld loot=%d lights=%d events=%d reachable=%d reachableOpen=%d altar=%d pool=%d treasureClosed=%d treasureOpen=%d corridorStub=%d unreachableOpen=%d\n",
           kind,dungeonKindName(kind),seed,DUN_X,DUN_Z,nR,(int)gDunEdges.size(),loopsAdded,deadEnds,corridorCells,
           (int)gDunLoot.size(),(int)gDunLights.size(),[&]{int c=0;for(auto&r:gDunRooms)if(r.event)c++;return c;}(),reachClosed,reachOpen,
           [&]{auto&r=gDunRooms[altarRoom];for(int z=r.z;z<r.z+r.d;z++)for(int x=r.x;x<r.x+r.w;x++)if(visClosed[dunMapIdx(x,z)])return 1;return 0;}(),
           [&]{auto&r=gDunRooms[poolRoom];for(int z=r.z;z<r.z+r.d;z++)for(int x=r.x;x<r.x+r.w;x++)if(visClosed[dunMapIdx(x,z)])return 1;return 0;}(),
           visClosed[dunMapIdx((int)gDunVault.x,(int)gDunVault.y)]?1:0,
           visOpen[dunMapIdx((int)gDunVault.x,(int)gDunVault.y)]?1:0,
           unreachNonTreasure,unreachOpen);
    for(int i=0;i<nR;i++){ auto&r=gDunRooms[i];
        printf("DUNGEON_ROOM kind=%d idx=%d name=%s x=%d z=%d w=%d d=%d role=%d degree=%d depth=%d shape=%d event=%d\n",
               kind,i,r.name,r.x,r.z,r.w,r.d,r.role,r.degree,r.depth,r.shape,r.event); }
    fflush(stdout);
    // Export mappa layout (PPM) per verifica/demo: DUNGEON_LAYOUT_PPM=path
    if(const char* ppmPath=getenv("DUNGEON_LAYOUT_PPM")){
        const int S=8; FILE* f=fopen(ppmPath,"wb");
        if(f){ fprintf(f,"P6\n%d %d\n255\n",DUN_X*S,DUN_Z*S);
            for(int z=0;z<DUN_Z;z++)for(int sy=0;sy<S;sy++)for(int x=0;x<DUN_X;x++){
                size_t ii=dunMapIdx(x,z); unsigned char rgb[3]={16,12,28};
                if(gDunCarved[ii]){ rgb[0]=196;rgb[1]=188;rgb[2]=176; }
                for(auto&r:gDunRooms) if(gDunCarved[ii]&&dunRoomCell(r,x,z)){
                    if(r.role==1){rgb[0]=96;rgb[1]=200;rgb[2]=120;}
                    else if(r.role==2){rgb[0]=190;rgb[1]=110;rgb[2]=255;}
                    else if(r.role==3){rgb[0]=255;rgb[1]=196;rgb[2]=64;}
                    else if(r.role==4){rgb[0]=92;rgb[1]=190;rgb[2]=235;}
                    else if(r.role==5){rgb[0]=235;rgb[1]=150;rgb[2]=90;}
                    else {rgb[0]=214;rgb[1]=206;rgb[2]=196;}
                    if(!dunRoomCell(r,x+1,z)||!dunRoomCell(r,x-1,z)||!dunRoomCell(r,x,z+1)||!dunRoomCell(r,x,z-1)){rgb[0]=70;rgb[1]=58;rgb[2]=92;}
                }
                if(gDunCarved[ii]&&gDunBlocked[ii]){rgb[0]=110;rgb[1]=96;rgb[2]=110;}
                bool isDoor=gDunDoorHorizontal?(z==gDunDoorZ&&abs(x-gDunDoorX)<=gDunDoorSpan/2):(x==gDunDoorX&&abs(z-gDunDoorZ)<=gDunDoorSpan/2);
                if(isDoor){rgb[0]=235;rgb[1]=60;rgb[2]=50;}
                for(auto&l:gDunLoot) if(x==l.x&&z==l.z){rgb[0]=255;rgb[1]=220;rgb[2]=40;}
                if(x==(int)gDunSpawn.x&&z==(int)gDunSpawn.y){rgb[0]=60;rgb[1]=255;rgb[2]=120;}
                if(x==(int)gDunExit.x&&z==(int)gDunExit.y){rgb[0]=200;rgb[1]=120;rgb[2]=255;}
                for(int sx=0;sx<S;sx++) fwrite(rgb,1,3,f);
            }
            fclose(f);
        }
    }
}
static void openDungeonDoor(){
    gDunDoorOpen = true;
    for (int o = -gDunDoorSpan/2; o <= gDunDoorSpan/2; o++) {
        int x = gDunDoorHorizontal ? gDunDoorX + o : gDunDoorX;
        int z = gDunDoorHorizontal ? gDunDoorZ : gDunDoorZ + o;
        for (int y = 1; y <= 8; y++) dunSet(x, y, z, AIR);
        gDunBlocked[dunMapIdx(x, z)] = 0;
    }
}
static bool dungeonWalkableWorld(float wx,float wz){
    int x=(int)floorf(wx/CUBE_SIZE),z=(int)floorf(wz/CUBE_SIZE);
    if(x<1||x>=DUN_X-1||z<1||z>=DUN_Z-1)return false;
    size_t i=dunMapIdx(x,z); return gDunCarved[i]&&!gDunBlocked[i];
}
static std::vector<Mesh> gDunCloudMeshes;
static long gDunCloudVertices = 0;
// Bounding box mesh dungeon: culling del pass lente (solo vicino al player)
struct DunMeshBounds { float minX,minY,minZ,maxX,maxY,maxZ; };
static std::vector<DunMeshBounds> gDunMeshBounds;
static std::vector<DunMeshBounds> gDunCloudBounds;
// Night 32: greedy meshing per tile spaziali 32x32. I dungeon grandi
// (camere 1.7x, corridoi larghi) erano ~700k vertici in mesh-scan con
// bounds enormi: culling inutile. Ora facce complanari stesso materiale
// si fondono in rettangoli (il dettaglio shader e' in coordinate mondo,
// quindi pavimenti/pareti restano dettagliati) e ogni tile ha bounds
// stretti, cosi' il culling per distanza taglia davvero.
static std::vector<Mesh> buildDungeonMeshes(){
    for (Mesh& m : gDunCloudMeshes) UnloadMesh(m);
    gDunCloudMeshes.clear(); gDunCloudVertices = 0;
    gDunMeshBounds.clear(); gDunCloudBounds.clear();
    std::vector<Mesh> out;
    struct Stream { std::vector<float> v,n,tc; std::vector<unsigned char> c;
                    std::vector<unsigned short> idx; };
    Stream opaque, cloud;
    auto flush=[&](Stream& st, std::vector<Mesh>& dst, std::vector<DunMeshBounds>& bounds){
        if(st.v.empty())return;
        DunMeshBounds b{1e9f,1e9f,1e9f,-1e9f,-1e9f,-1e9f};
        for(size_t i=0;i+2<st.v.size();i+=3){
            b.minX=std::min(b.minX,st.v[i]); b.maxX=std::max(b.maxX,st.v[i]);
            b.minY=std::min(b.minY,st.v[i+1]); b.maxY=std::max(b.maxY,st.v[i+1]);
            b.minZ=std::min(b.minZ,st.v[i+2]); b.maxZ=std::max(b.maxZ,st.v[i+2]);
        }
        bounds.push_back(b);
        Mesh m={0};m.vertexCount=(int)(st.v.size()/3);m.triangleCount=(int)(st.idx.size()/3);
        m.vertices=(float*)MemAlloc(st.v.size()*sizeof(float));memcpy(m.vertices,st.v.data(),st.v.size()*sizeof(float));
        m.normals=(float*)MemAlloc(st.n.size()*sizeof(float));memcpy(m.normals,st.n.data(),st.n.size()*sizeof(float));
        m.texcoords=(float*)MemAlloc(st.tc.size()*sizeof(float));memcpy(m.texcoords,st.tc.data(),st.tc.size()*sizeof(float));
        m.colors=(unsigned char*)MemAlloc(st.c.size());memcpy(m.colors,st.c.data(),st.c.size());
        m.indices=(unsigned short*)MemAlloc(st.idx.size()*sizeof(unsigned short));memcpy(m.indices,st.idx.data(),st.idx.size()*sizeof(unsigned short));
        UploadMesh(&m,false);dst.push_back(m);
        st.v.clear();st.n.clear();st.tc.clear();st.c.clear();st.idx.clear();
    };
    auto emitQuad=[&](uint8_t id, const FaceDef& F, float anim, float phase,
                      const float verts[4][3]){
        bool isCloud=(id==CLOUD_SOFT||id==CLOUD);
        Stream& st=isCloud?cloud:opaque;
        if((int)(st.v.size()/3)>=60000)
            flush(st,isCloud?gDunCloudMeshes:out,isCloud?gDunCloudBounds:gDunMeshBounds);
        unsigned short base=(unsigned short)(st.v.size()/3);
        const int order[6]={0,1,2,0,2,3};
        for(int k=0;k<6;k++)st.idx.push_back(base+order[k]);
        Color col=artisticPalette(id);
        float ambient=gDunKind==1?0.84f:(gDunKind==2?0.74f:(gDunKind==3?0.50f:0.58f));
        float shade=isEmissiveBlock(id)?1.0f:F.shade*ambient;
        unsigned char a=255;
        if(id==PORTAL_CORE)a=198; else if(id==LANTERN||id==EMBER||id==LAVA)a=208;
        else if(isEmissiveBlock(id))a=200; else if(id==WATER_DEEP||id==WATERFALL)a=140;
        else if(id==BANNER_PURPLE||id==BANNER_GOLD)a=238;
        else if(id==LEAVES_VOID||id==LEAVES_VOID_PINK)a=230;
        else if(isCloud)a=228; else if(id==SNOW)a=252;
        else if(id==WOOD||id==WOOD_DARK||id==BARK||id==LEAVES||id==LEAVES_DARK||id==LEAVES_LIGHT)a=250;
        else if(id==STONE_BRICK||id==STONE_LIGHT||id==STONE_WORN||id==MORTAR||id==ROCK||id==ROCK_DARK||id==MOSS)a=246;
        else if(id==CLOTH_BLUE)a=238;
        else if(id==IRON||id==BRASS)a=234;
        for(int k=0;k<4;k++){
            st.v.push_back(verts[k][0]*CUBE_SIZE);
            st.v.push_back(verts[k][1]*CUBE_SIZE);
            st.v.push_back(verts[k][2]*CUBE_SIZE);
            st.n.push_back(F.normal[0]);st.n.push_back(F.normal[1]);st.n.push_back(F.normal[2]);
            st.tc.push_back(anim);st.tc.push_back(phase);
            st.c.push_back((unsigned char)std::clamp(col.r*shade,0.0f,255.0f));
            st.c.push_back((unsigned char)std::clamp(col.g*shade,0.0f,255.0f));
            st.c.push_back((unsigned char)std::clamp(col.b*shade,0.0f,255.0f));st.c.push_back(a);
        }
    };
    const int TILE=32;
    for(int tileZ=0;tileZ<DUN_Z;tileZ+=TILE)for(int tileX=0;tileX<DUN_X;tileX+=TILE){
        const int tileLo[3]={tileX,0,tileZ};
        const int tileHi[3]={std::min(DUN_X,tileX+TILE),DUN_Y,std::min(DUN_Z,tileZ+TILE)};
        for(int f=0;f<6;f++){
            const FaceDef& F=FACES[f];
            const int axis=f/2;                       // asse normale
            const int u=(axis+1)%3, v=(axis+2)%3;     // assi tangenti
            const int u0=tileLo[u], u1=tileHi[u], v0=tileLo[v], v1=tileHi[v];
            const int UW=u1-u0, VH=v1-v0;
            std::vector<int> mask((size_t)UW*VH,0);
            std::vector<uint8_t> used((size_t)UW*VH,0);
            for(int s=tileLo[axis];s<tileHi[axis];s++){ // solo slice del tile: niente duplicati
                std::fill(mask.begin(),mask.end(),0);
                for(int vv=0;vv<VH;vv++)for(int uu=0;uu<UW;uu++){
                    int cell[3]; cell[axis]=s; cell[u]=u0+uu; cell[v]=v0+vv;
                    uint8_t id=dunGet(cell[0],cell[1],cell[2]);
                    if(id==AIR)continue;
                    uint8_t nid=dunGet(cell[0]+F.dx,cell[1]+F.dy,cell[2]+F.dz);
                    if(nid!=AIR&&nid!=WATER&&nid!=WATER_DEEP&&nid!=CLOUD_SOFT&&nid!=WATERFALL)continue;
                    bool isCloud=(id==CLOUD_SOFT||id==CLOUD);
                    if(isCloud&&nid==CLOUD_SOFT)continue;
                    float anim=0.0f, phase=0.0f;
                    if(id==BANNER_PURPLE||id==BANNER_GOLD){anim=1.0f;
                        phase=std::clamp((12.0f-(float)cell[1])/8.0f,0.0f,1.0f);}
                    else if(id==WATERFALL){anim=2.0f;phase=hash3D(cell[0],0,cell[2],12345u);}
                    else if(isCloud){anim=3.0f;phase=0.0f;}
                    else if(id==LEAVES_VOID||id==LEAVES_VOID_PINK){anim=4.0f;
                        phase=hash3D(cell[0],cell[1],cell[2],2468u);}
                    if(anim!=0.0f&&!isCloud){
                        // Fase per-cella: faccia singola, niente fusione
                        float verts[4][3];
                        for(int k=0;k<4;k++)for(int a2=0;a2<3;a2++)
                            verts[k][a2]=(float)cell[a2]+F.v[k][a2];
                        emitQuad(id,F,anim,phase,verts);
                        continue;
                    }
                    mask[(size_t)vv*UW+uu]=(int)id+1;
                }
                std::fill(used.begin(),used.end(),0);
                for(int vv=0;vv<VH;vv++)for(int uu=0;uu<UW;uu++){
                    size_t mi=(size_t)vv*UW+uu;
                    int key=mask[mi];
                    if(!key||used[mi])continue;
                    int w=1;
                    while(uu+w<UW&&mask[mi+w]==key&&!used[mi+w])w++;
                    int h=1; bool grow=true;
                    while(vv+h<VH&&grow){
                        for(int k=0;k<w;k++){
                            size_t mj=(size_t)(vv+h)*UW+uu+k;
                            if(mask[mj]!=key||used[mj]){grow=false;break;}
                        }
                        if(grow)h++;
                    }
                    for(int dv=0;dv<h;dv++)for(int du=0;du<w;du++)
                        used[(size_t)(vv+dv)*UW+uu+du]=1;
                    int cell[3]; cell[axis]=s; cell[u]=u0+uu; cell[v]=v0+vv;
                    float verts[4][3];
                    for(int k=0;k<4;k++)for(int a2=0;a2<3;a2++){
                        if(a2==axis) verts[k][a2]=(float)cell[a2]+F.v[k][a2];
                        else if(a2==u) verts[k][a2]=(float)(u0+uu)+(F.v[k][a2]>0.5f?(float)w:0.0f);
                        else verts[k][a2]=(float)(v0+vv)+(F.v[k][a2]>0.5f?(float)h:0.0f);
                    }
                    uint8_t id=(uint8_t)(key-1);
                    bool isCloud=(id==CLOUD_SOFT||id==CLOUD);
                    emitQuad(id,F,isCloud?3.0f:0.0f,0.0f,verts);
                }
            }
        }
        flush(opaque,out,gDunMeshBounds);
        flush(cloud,gDunCloudMeshes,gDunCloudBounds);
    }
    gDunVertices=0; for(auto&m:out)gDunVertices+=m.vertexCount;
    for(auto&m:gDunCloudMeshes)gDunCloudVertices+=m.vertexCount;
    printf("DUNGEON_MESH meshes=%d vertices=%ld cloudMeshes=%d cloudVertices=%ld\n",
           (int)out.size(),gDunVertices,(int)gDunCloudMeshes.size(),gDunCloudVertices); fflush(stdout);
    return out;
}
static void drawDungeonMinimap(Vector3 playerPos){
    const float scale=150.0f/(float)DUN_X;
    const int ox=1920-174,oy=34;
    const int mw=(int)(DUN_X*scale), mh=(int)(DUN_Z*scale);
    DrawRectangle(ox-8,oy-8,mw+16,mh+64,Color{18,14,28,205});
    DrawText(dungeonKindName(gDunKind),ox,oy+1,18,Color{255,220,170,255});
    // Night 34: base minimappa in texture cache. Prima ~46k DrawRectangle
    // a frame (camere grandi = piu' celle scavate); ora 1 draw call,
    // rigenerata solo a nuovo dungeon o apertura porta del tesoro.
    static Texture2D mapTex = {0};
    static int mapGen = -1, mapKind = -1; static bool mapDoor = false;
    if(mapGen!=gDunGenCounter||mapKind!=gDunKind||mapDoor!=gDunDoorOpen){
        if(mapTex.id) UnloadTexture(mapTex);
        Image img = GenImageColor(DUN_X, DUN_Z, Color{0,0,0,0});
        for(int z=0;z<DUN_Z;z++)for(int x=0;x<DUN_X;x++){
            if(!gDunCarved[dunMapIdx(x,z)])continue;
            Color col=gDunBlocked[dunMapIdx(x,z)]?Color{92,74,84,255}:(gDunKind==1?Color{92,150,82,255}:(gDunKind==2?Color{150,142,132,255}:(gDunKind==3?Color{148,142,168,255}:(gDunKind==4?Color{216,178,96,255}:Color{150,132,112,255}))));
            ImageDrawPixel(&img,x,z,col);
        }
        mapTex = LoadTextureFromImage(img);
        SetTextureFilter(mapTex, TEXTURE_FILTER_POINT);
        UnloadImage(img);
        mapGen=gDunGenCounter; mapKind=gDunKind; mapDoor=gDunDoorOpen;
        printf("MINIMAP_CACHE rebuilt gen=%d kind=%d\n",mapGen,mapKind); fflush(stdout);
    }
    DrawTexturePro(mapTex, Rectangle{0,0,(float)DUN_X,(float)DUN_Z},
                   Rectangle{(float)ox,(float)(oy+22),(float)mw,(float)mh},
                   Vector2{0,0}, 0.0f, WHITE);
    for(auto&r:gDunRooms) if(r.role==3||r.role==2)
        DrawCircleLines(ox+(int)((r.x+r.w/2)*scale),oy+22+(int)((r.z+r.d/2)*scale),7,
            r.role==3?GOLD:Color{190,120,255,255});
    DrawCircle(ox+(int)(gDunExit.x*scale),oy+22+(int)(gDunExit.y*scale),5+sinf((float)GetTime()*5)*1.6f,Color{190,120,255,255});
    DrawCircleLines(ox+(int)(gDunExit.x*scale),oy+22+(int)(gDunExit.y*scale),9,Color{230,190,255,255});
    if(!gDunDoorOpen) DrawCircle(ox+(int)(gDunDoorX*scale),oy+22+(int)(gDunDoorZ*scale),4,Color{235,60,50,255});
    DrawCircle(ox+(int)(gDunAltar.x*scale),oy+22+(int)(gDunAltar.y*scale),4,Color{120,230,255,255});
    for(auto&l:gDunLoot) if(!l.taken){DrawCircle(ox+(int)(l.x*scale),oy+22+(int)(l.z*scale),4,GOLD);DrawCircleLines(ox+(int)(l.x*scale),oy+22+(int)(l.z*scale),6+sinf((float)GetTime()*4+l.x)*1.2f,Color{255,230,150,255});}
    int px=(int)(playerPos.x/CUBE_SIZE),pz=(int)(playerPos.z/CUBE_SIZE);
    DrawCircle(ox+(int)(px*scale),oy+22+(int)(pz*scale),6,Color{255,92,64,255});
    DrawCircleLines(ox+(int)(px*scale),oy+22+(int)(pz*scale),8,WHITE);
    // Night 24: legenda minimappa compatta (uscita/loot/altare/tu)
    int ly=oy+26+mh;
    DrawCircle(ox+6,ly+7,5,Color{190,120,255,255}); DrawText("uscita",ox+15,ly,15,Color{230,215,255,255});
    DrawCircle(ox+72,ly+7,5,GOLD); DrawText("loot",ox+81,ly,15,Color{255,235,180,255});
    DrawCircle(ox+118,ly+7,5,Color{255,92,64,255}); DrawText("tu",ox+127,ly,15,WHITE);
}

// ----------------------------------------------------------------------------
// Finestra di debug: scrittura dei file condivisi con debug_view.exe
// ----------------------------------------------------------------------------

// Scrive la mappa semplificata (un campione ogni DEBUG_SAMPLE_STEP celle)
// per la vista 3D dall'alto della finestra di debug.
static void writeDebugMapFile() {
    const int sampleW = (WORLD_X + DEBUG_SAMPLE_STEP - 1) / DEBUG_SAMPLE_STEP;
    const int sampleH = (WORLD_Z + DEBUG_SAMPLE_STEP - 1) / DEBUG_SAMPLE_STEP;
    std::vector<uint16_t> heights((size_t)sampleW * sampleH, 0);
    std::vector<uint8_t>  colors((size_t)sampleW * sampleH, 0);

    for (int j = 0; j < sampleH; j++) {
        for (int i = 0; i < sampleW; i++) {
            int cellX = std::min(WORLD_X - 1, i * DEBUG_SAMPLE_STEP + DEBUG_SAMPLE_STEP / 2);
            int cellZ = std::min(WORLD_Z - 1, j * DEBUG_SAMPLE_STEP + DEBUG_SAMPLE_STEP / 2);
            int h = heightMap[mapIdx(cellX, cellZ)];
            size_t idx = (size_t)j * sampleW + i;
            heights[idx] = (uint16_t)std::max(0, h);
            if (h > 0) {
                // Colore del blocco in cima alla colonna; le decorazioni vengono
                // riportate alla zona tecnica (rosso/verde/giallo) per debug_view
                uint8_t topId = gridData[gridIdx(cellX, h, cellZ)];
                if (topId > VOID_ROCK) {
                    size_t mi = mapIdx(cellX, cellZ);
                    if (pathMask[mi] > 0.52f) topId = PLAIN;
                    else if (floatHeightMap[mi] >= (float)YELLOW_START_VOXELS) topId = PEAK;
                    else topId = SLOPE;
                }
                colors[idx] = topId;
            }
        }
    }

    std::ofstream out(DEBUG_MAP_FILE, std::ios::binary | std::ios::trunc);
    if (!out) return;

    DebugMapHeader header = {};
    header.magic = DEBUG_MAP_MAGIC;
    header.width = sampleW;
    header.height = sampleH;
    header.stepCells = DEBUG_SAMPLE_STEP;
    header.cubeSize = CUBE_SIZE;
    header.worldWidth = WORLD_X * CUBE_SIZE;
    header.worldDepth = WORLD_Z * CUBE_SIZE;

    out.write((const char*)&header, sizeof(header));
    out.write((const char*)heights.data(), (std::streamsize)(heights.size() * sizeof(uint16_t)));
    out.write((const char*)colors.data(), (std::streamsize)colors.size());
}

// Scrive lo stato dinamico: quali chunk hanno una mesh pronta/in coda e
// posizione/direzione del personaggio. Chiamata piu' volte al secondo.
static void writeDebugStateFile(float playerX, float playerY, float playerZ, float playerYaw) {
    static std::vector<uint8_t> states;
    states.resize((size_t)CHUNKS_X * CHUNKS_Z);

    int rendered = 0;
    int dirty = 0;
    for (size_t i = 0; i < states.size(); i++) {
        const Chunk& ch = chunks[i];
        uint8_t s = DEBUG_CHUNK_EMPTY;
        if (ch.isDirty) {
            s = DEBUG_CHUNK_DIRTY;
            dirty++;
        } else if (ch.hasMesh) {
            s = DEBUG_CHUNK_RENDER;
            rendered++;
        }
        states[i] = s;
    }

    std::ofstream out(DEBUG_STATE_FILE, std::ios::binary | std::ios::trunc);
    if (!out) return;

    DebugStateHeader header = {};
    header.magic = DEBUG_STATE_MAGIC;
    header.timestampMs = debugNowMs();
    header.chunkCountX = CHUNKS_X;
    header.chunkCountZ = CHUNKS_Z;
    header.renderedChunks = rendered;
    header.dirtyChunks = dirty;
    header.playerX = playerX;
    header.playerY = playerY;
    header.playerZ = playerZ;
    header.playerYaw = playerYaw;

    out.write((const char*)&header, sizeof(header));
    out.write((const char*)states.data(), (std::streamsize)states.size());
}

// Altezza (in voxel) della cella del terreno alle coordinate mondo XZ.
// Restituisce -1 se fuori dal mondo o nel void (cella senza terreno).
static int cellHeightAtWorld(float worldX, float worldZ) {
    int cellX = (int)floorf(worldX / CUBE_SIZE);
    int cellZ = (int)floorf(worldZ / CUBE_SIZE);
    if (cellX < 0 || cellX >= WORLD_X || cellZ < 0 || cellZ >= WORLD_Z) return -1;
    int h = heightMap[mapIdx(cellX, cellZ)];
    return (h <= 0) ? -1 : h;
}

// Altezza della superficie del terreno (in unita' mondo) alle coordinate XZ.
// Restituisce false se il punto e' fuori dal mondo o nel void.
static bool groundHeightAtWorld(float worldX, float worldZ, float& outGroundY) {
    int h = cellHeightAtWorld(worldX, worldZ);
    if (h < 0) return false;
    outGroundY = (float)(h + 1) * CUBE_SIZE; // superficie sopra il voxel piu' alto
    return true;
}

// Tipo del blocco in cima alla colonna alle coordinate mondo XZ.
// Restituisce AIR nel void o fuori dal mondo.
static uint8_t topBlockAtWorld(float worldX, float worldZ) {
    int cellX = (int)floorf(worldX / CUBE_SIZE);
    int cellZ = (int)floorf(worldZ / CUBE_SIZE);
    if (cellX < 0 || cellX >= WORLD_X || cellZ < 0 || cellZ >= WORLD_Z) return AIR;
    int h = heightMap[mapIdx(cellX, cellZ)];
    if (h <= 0) return AIR;
    return gridData[gridIdx(cellX, h, cellZ)];
}

// Stato del personaggio: due cubi blu impilati
struct Player {
    Vector3 position; // punto ai piedi del personaggio, sulla superficie del terreno
    Vector2 velocity; // velocita' lungo X e Z (unita' mondo al secondo)
    float yaw;        // rotazione del personaggio in radianti (0 = guarda verso -Z)
};

// ----------------------------------------------------------------------------
// Nebbia matematica del void
// ----------------------------------------------------------------------------
// Sfondo: gradiente verticale esponenziale piu' un alone radiale.
// Nessuna texture: ogni colore e' calcolato da una formula.
static Color lerpColor(Color a, Color b, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return Color{
        (unsigned char)floorf(a.r + (b.r - a.r) * t + 0.5f),
        (unsigned char)floorf(a.g + (b.g - a.g) * t + 0.5f),
        (unsigned char)floorf(a.b + (b.b - a.b) * t + 0.5f),
        255
    };
}

static void drawVoidGradient(bool darkCastle=false, float time=0.0f) {
    const int width = 1920;
    const int height = 1080;
    const int strips = 96;
    float alt = sinf(gEnv.dayT * 6.2831853f); // -1 mezzanotte, 0 alba/tramonto, 1 mezzogiorno
    float dayF = std::clamp(alt * 1.6f, 0.0f, 1.0f);
    float nightF = std::clamp(-alt * 1.8f, 0.0f, 1.0f);
    float duskF = std::clamp(1.0f - fabsf(alt) * 2.6f, 0.0f, 1.0f);
    if (darkCastle) { dayF *= 0.25f; nightF = std::max(nightF, 0.72f); duskF *= 0.4f; }
    auto mix3 = [](Color a, Color b, Color c, float fb, float fc) {
        Color r = lerpColor(a, b, fb);
        return lerpColor(r, c, fc);
    };
    Color topColor = mix3(Color{14,10,36,255}, Color{58,84,140,255}, Color{70,44,96,255}, dayF, duskF * 0.7f);
    Color horizonColor = mix3(Color{92,62,128,255}, Color{150,150,190,255}, Color{238,138,84,255}, dayF, duskF);
    Color bottomColor = mix3(Color{22,12,44,255}, Color{84,84,128,255}, Color{96,52,80,255}, dayF, duskF * 0.8f);
    if (gEnv.weather == 1 || gEnv.weather == 3) { // meteo: cielo grigio-viola desaturato
        topColor = lerpColor(topColor, Color{52,54,78,255}, 0.55f);
        horizonColor = lerpColor(horizonColor, Color{104,102,128,255}, 0.55f);
        bottomColor = lerpColor(bottomColor, Color{44,42,66,255}, 0.55f);
    }
    for (int i = 0; i < strips; i++) {
        float t = (float)i / (float)(strips - 1);
        Color color = (t < 0.58f)
            ? lerpColor(topColor, horizonColor, powf(t / 0.58f, 1.65f))
            : lerpColor(horizonColor, bottomColor, powf((t - 0.58f) / 0.42f, 1.25f));
        int y0 = (i * height) / strips;
        int y1 = ((i + 1) * height) / strips;
        DrawRectangle(0, y0, width, std::max(1, y1 - y0), color);
    }
    // Stelle deterministiche + aurora viola/verde di notte
    if (nightF > 0.05f) {
        for (int i = 0; i < 240; i++) {
            float hx = hash3D(i, 7, 13, 4242u), hy = hash3D(i, 11, 3, 4243u);
            int sx = (int)(hx * width), sy = (int)(hy * hy * height * 0.62f);
            unsigned char a = (unsigned char)(nightF * (90.0f + hx * 150.0f));
            int sz = (hy > 0.92f) ? 3 : 2;
            DrawRectangle(sx, sy, sz, sz, Color{235, 238, 255, a});
        }
        for (int band = 0; band < 3; band++) {
            for (int x = 0; x < width; x += 16) {
                float yy = 120.0f + band * 54.0f + sinf((float)x * 0.0022f + time * 0.05f + band * 1.7f) * 46.0f;
                unsigned char a = (unsigned char)(nightF * (26 - band * 6));
                Color c = (band == 1) ? Color{150, 90, 230, a} : Color{80, 230, 170, a};
                DrawRectangle(x, (int)yy, 16, 34 - band * 7, c);
            }
        }
        // Luna pallida
        float mx = width * (0.72f - gEnv.dayT * 0.18f), my = height * (0.30f - nightF * 0.13f);
        DrawCircle((int)mx, (int)my, 34.0f, Color{232, 236, 248, (unsigned char)(nightF * 235)});
        DrawCircle((int)mx + 14, (int)my - 8, 30.0f, Color{topColor.r, topColor.g, topColor.b, (unsigned char)(nightF * 200)});
    }
    // Sole basso caldo ad alba/tramonto
    if (duskF > 0.08f && !darkCastle) {
        float sx = width * (gEnv.dayT < 0.25f ? 0.22f : 0.78f);
        float sy = height * 0.52f;
        DrawCircleGradient(Vector2{sx, sy}, 340.0f,
                           Color{255, 166, 84, (unsigned char)(duskF * 120)}, Color{255, 166, 84, 0});
        DrawCircle((int)sx, (int)sy, 30.0f, Color{255, 206, 140, (unsigned char)(duskF * 240)});
    }
    float radius = std::max((float)width, (float)height) * 0.72f;
    Vector2 center = { width / 2.0f, (float)((int)(height * 0.46f)) };
    DrawCircleGradient(center, radius,
                       Color{150, 104, 190, (unsigned char)(26 + nightF * 22)},
                       Color{150, 104, 190, 0});
}

// Meteo a schermo: pioggia/neve/nebbia deterministiche, vento coerente.
static void drawWeatherOverlay(float time) {
    if (gEnv.weather == 0) return;
    float wx = cosf(gEnv.windAngle) * gEnv.windStrength;
    if (gEnv.weather == 1) { // pioggia: streaks diagonali lente
        for (int i = 0; i < 260; i++) {
            float hx = hash3D(i, 3, 9, 777u), hy = hash3D(i, 5, 1, 778u);
            float speed = 0.55f + hx * 0.35f;
            float y = fmodf(hy + time * speed, 1.0f) * 1180.0f - 50.0f;
            float x = fmodf(hx * 1.13f + time * 0.03f * wx, 1.0f) * 2020.0f - 50.0f;
            DrawLineEx(Vector2{x, y}, Vector2{x + wx * 9.0f, y + 26.0f}, 2.0f, Color{170, 205, 240, 105});
        }
    } else if (gEnv.weather == 2) { // neve: fiocchi voxel che derivano
        for (int i = 0; i < 220; i++) {
            float hx = hash3D(i, 8, 2, 888u), hy = hash3D(i, 4, 6, 889u);
            float y = fmodf(hy + time * (0.045f + hx * 0.05f), 1.0f) * 1140.0f - 30.0f;
            float x = fmodf(hx + sinf(time * 0.35f + i) * 0.008f + time * 0.008f * wx, 1.0f) * 1980.0f - 30.0f;
            int sz = 3 + (int)(hx * 5.0f);
            DrawRectangle((int)x, (int)y, sz, sz, Color{242, 247, 255, 175});
        }
    } else { // nebbia bassa: bande morbide che scorrono col vento
        for (int band = 0; band < 7; band++) {
            float y = 560.0f + band * 74.0f + sinf(time * 0.07f + band * 1.9f) * 18.0f;
            float off = fmodf(time * 14.0f * wx + band * 317.0f, 640.0f) - 320.0f;
            for (int x = -1; x < 4; x++)
                DrawCircleGradient(Vector2{x * 640.0f + off + 320.0f, y}, 330.0f,
                                   Color{196, 190, 220, 34}, Color{196, 190, 220, 0});
        }
    }
}

// Shader terreno:
//   distanceFog = 1 - exp(-(distanza * densita')^2)
//   heightFog   = 1 / (1 + exp((y - FOG_TOP_Y) * falloff))
// La seconda formula e' una sigmoide: sotto la quota della nebbia tende a
// 1, sopra tende a 0. I picchi nel void partono sotto la quota e quindi
// emergono gradualmente; l'isola giocabile sta sopra e resta leggibile.
static const char* FOG_VERTEX_SHADER = R"GLSL(
#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
uniform float time;
uniform vec2 windVec; // vento globale coerente (direzione * forza)
out vec3 fragPosition;
out vec3 fragNormal;
out vec4 fragColor;
out vec2 fragAnim; // x: tipo animazione dungeon, y: fase/peso
void main()
{
    vec3 pos = vertexPosition;
    float anim = vertexTexCoord.x;
    float phase = vertexTexCoord.y;
    // Vento unico e coerente: stendardi e foglie ondeggiano, nuvole
    // derivano lente. Ampiezze piccole in celle (0.017) = niente shimmer.
    if (anim > 0.5 && anim < 1.5) {          // stendardo: ancorato in alto
        float hang = clamp(phase, 0.0, 1.0);
        float wave = sin(time * 0.95 + pos.x * 55.0 + pos.z * 41.0 - pos.y * 34.0);
        float wave2 = sin(time * 1.45 + pos.x * 90.0 - pos.y * 55.0);
        pos.x += (wave * windVec.x + wave2 * 0.18) * hang * hang * 0.017;
        pos.z += (wave * windVec.y) * hang * hang * 0.017;
        pos.y += wave2 * hang * 0.16 * 0.017;
    } else if (anim > 2.5 && anim < 3.5) {   // nuvola: deriva lenta
        pos.x += (sin(time * 0.045 + phase * 6.2831) * 0.7 + windVec.x * 0.9) * 0.017;
        pos.z += (cos(time * 0.032 + phase * 4.7) * 0.5 + windVec.y * 0.9) * 0.017;
        pos.y += sin(time * 0.065 + phase * 9.4) * 0.22 * 0.017;
    } else if (anim > 3.5 && anim < 4.5) {   // foglie: respiro al vento
        float sway = sin(time * 0.80 + pos.x * 70.0 + pos.z * 58.0 + pos.y * 22.0);
        pos.x += sway * windVec.x * 0.34 * 0.017;
        pos.z += sway * windVec.y * 0.34 * 0.017;
        pos.y += sin(time * 1.10 + pos.x * 95.0) * 0.10 * 0.017;
    }
    fragPosition = (matModel * vec4(pos, 1.0)).xyz;
    fragNormal = normalize(mat3(matModel) * vertexNormal);
    fragColor = vertexColor;
    fragAnim = vertexTexCoord;
    gl_Position = mvp * vec4(pos, 1.0);
}
)GLSL";

static const char* FOG_FRAGMENT_SHADER = R"GLSL(
#version 330
in vec3 fragPosition;
in vec3 fragNormal;
in vec4 fragColor;
in vec2 fragAnim;
uniform vec3 cameraPosition;
uniform vec3 sunDirection;
uniform sampler2D shadowMap;
uniform mat4 lightVP;
uniform int shadowEnabled;
uniform vec3 fogColor;
uniform float fogDensity;
uniform float fogTop;
uniform float fogHeightFalloff;
uniform float time;
uniform float lightScale;
uniform vec3 sunColor;     // colore/intensita' sole o luna
uniform vec3 ambientTint;  // tinta ambiente giorno/notte/meteo
uniform float season;      // 0 primavera 1 estate 2 autunno 3 inverno
uniform float saturation;  // grading meteo/ora
// Lente di occlusione circolare attorno al player (screen-space):
// foreground tra camera e player dissolto con bordo a gradiente.
uniform vec2 lensCenterPx;   // centro player in pixel (origine basso-sinistra)
uniform vec3 lensPlayerPos;  // piedi player (mondo)
uniform float lensStrength;  // 0..1, ammorbidita in CPU (niente pop)
uniform int lensPass;        // 0 opaco, 1 anello trasparente, 2 trasparente normale
// Luci finte (Fase G): massimo 16 luci puntiformi vicine alla camera/player
uniform int lightCount;
uniform vec3 lightPos[16];
uniform vec3 lightColor[16];
uniform float lightRadius[16];
out vec4 finalColor;
void main()
{
    float dist = length(cameraPosition - fragPosition);
    // --- Lente occlusione: solo foreground sopra i piedi del player ---
    float lensAlpha = 1.0;
    float lensT = 1.0;
    if (lensStrength > 0.001) {
        float playerDist = length(cameraPosition - lensPlayerPos);
        float screenDist = length(gl_FragCoord.xy - lensCenterPx);
        // Niente dissolvenza sulle facce superiori basse (basamento/tetti
        // cutaway): altrimenti la lente sembra un tappeto viola sul pavimento.
        bool lowTopFace = abs(fragNormal.y) > 0.7 && fragPosition.y < lensPlayerPos.y + 0.085;
        if (dist < playerDist - 0.015 && fragPosition.y > lensPlayerPos.y + 0.003
            && !lowTopFace && screenDist < 250.0) {
            lensT = smoothstep(125.0, 250.0, screenDist);
            float target = mix(0.06, 1.0, lensT);
            lensAlpha = mix(1.0, target, lensStrength);
        }
    }
    if (lensPass == 0 && lensAlpha < 0.985) discard;
    if (lensPass == 1 && lensAlpha >= 0.985) discard;
    float distanceFog = 1.0 - exp(-pow(dist * fogDensity, 2.0));
    float heightFog = 1.0 / (1.0 + exp((fragPosition.y - fogTop) * fogHeightFalloff));

    // Variazione lenta e continua della densita': veli di nebbia matematici,
    // senza texture e senza rumore casuale per pixel.
    float wisps = 1.0; // fog statica: i veli animati scintillavano in movimento

    // Il canale alpha del colore vertice distingue i materiali speciali:
    // alpha 255 = normale, alpha 200 = emissivo, alpha 140 = acqua.
    float alpha = fragColor.a;
    bool emissive = (alpha > 0.72 && alpha < 0.86);
    bool windowGlow = (alpha > 0.72 && alpha < 0.765);
    bool portalGlow = (alpha >= 0.765 && alpha < 0.805);
    bool warmGlow = (alpha >= 0.805 && alpha < 0.845);
    bool glass = (alpha > 0.62 && alpha <= 0.72);
    bool foliage = (alpha >= 0.86 && alpha < 0.97);
    bool water = (alpha > 0.45 && alpha <= 0.62);
    bool voidPeak = (alpha <= 0.45);
    bool animBanner = (fragAnim.x > 0.5 && fragAnim.x < 1.5);
    bool animFall   = (fragAnim.x > 1.5 && fragAnim.x < 2.5);
    bool animCloud  = (fragAnim.x > 2.5 && fragAnim.x < 3.5);
    bool animLeaves = (fragAnim.x > 3.5 && fragAnim.x < 4.5);
    if (animFall) water = true;
    if (animLeaves) foliage = true;

    // Adapter materiali prop: alpha = classe materiale (vedi faceColorKey).
    // Pattern procedurali stabili in coordinate mondo/cella: venature legno,
    // giunti pietra sfalsati, tegole a file, trama tessuto, metallo spazzolato,
    // intonaco crepato, corda intrecciata. Niente texture esterne.
    bool matWood    = (alpha > 0.972);
    bool matStone   = (alpha > 0.955 && alpha <= 0.972);
    bool matTile    = (alpha > 0.940 && alpha <= 0.955);
    bool matFabric  = (alpha > 0.925 && alpha <= 0.940);
    bool matMetal   = (alpha > 0.910 && alpha <= 0.925);
    bool matRope    = (alpha > 0.880 && alpha <= 0.890);
    bool matPlaster = (alpha > 0.865 && alpha <= 0.880);
    vec3 N = normalize(fragNormal);
    vec3 cellPos = fragPosition / 0.017;              // coordinate in celle
    vec3 micro = floor(fragPosition / 0.0085);        // micro-voxel 0,5 cella
    float hash = fract(sin(dot(micro, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
    float hash2 = fract(sin(dot(floor(fragPosition / 0.034), vec3(26.651, 11.135, 83.211))) * 28001.8384);
    float hashCell = fract(sin(dot(floor(cellPos), vec3(17.13, 41.7, 9.31))) * 24634.63);
    // UV tangenti in celle, assi mondo: pattern coerenti sulle facce
    vec2 uv = abs(N.x) > 0.5 ? cellPos.zy : (abs(N.z) > 0.5 ? cellPos.xy : cellPos.xz);
    vec3 tang = abs(N.y) > 0.8 ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0);
    vec3 T = normalize(cross(tang, N));
    vec3 B = cross(N, T);
    float groove = smoothstep(0.42, 0.5, abs(fract(uv.x) - 0.5))
                 * smoothstep(0.42, 0.5, abs(fract(uv.y) - 0.5));
    float pattern = 1.0;      // moltiplicatore colore del pattern
    float bumpAmt = 0.10;     // forza normal mapping micropixel
    float roughness = water || glass ? 0.12 : (emissive ? 0.35 : 0.62 + hash2 * 0.33);
    if (matWood) {
        // Venature lungo la fibra + nodi occasionali + giunti assi ogni 3 celle
        float grain = sin(uv.x * 22.0 + sin(uv.y * 2.6 + hashCell * 6.28) * 2.2);
        float knot = smoothstep(0.92, 0.995, sin(uv.x * 3.1 + hashCell * 40.0)
                                             * sin(uv.y * 3.7 - hashCell * 31.0));
        float plank = smoothstep(0.46, 0.5, abs(fract(uv.y / 3.0) - 0.5));
        pattern = 0.92 + grain * 0.040 - knot * 0.13 - plank * 0.07;
        bumpAmt = 0.16; roughness = 0.72 + hash2 * 0.22;
    } else if (matStone) {
        // Corsi di blocchi sfalsati con malta scura nei giunti + crepe
        float row = floor(uv.y / 2.0);
        float jointY = smoothstep(0.44, 0.5, abs(fract(uv.y / 2.0) - 0.5));
        float jointX = smoothstep(0.45, 0.5, abs(fract((uv.x + mod(row, 2.0) * 2.0) / 4.0) - 0.5));
        float crack = smoothstep(0.965, 1.0, sin(uv.x * 5.3 + hashCell * 51.0)
                                            * sin(uv.y * 6.1 - hashCell * 23.0));
        pattern = 0.93 + hashCell * 0.10 - max(jointY, jointX) * 0.20 - crack * 0.22;
        bumpAmt = 0.20; roughness = 0.86 + hash2 * 0.14;
    } else if (matTile) {
        // Tegole: file orizzontali con ombra sotto il bordo, colonne sfalsate
        float rowF = fract(uv.y / 2.0);
        float tileShade = 0.90 + 0.16 * smoothstep(0.0, 0.55, rowF);
        float colJoint = smoothstep(0.44, 0.5, abs(fract((uv.x + floor(uv.y / 2.0)) / 2.0) - 0.5));
        pattern = tileShade * (0.94 + hashCell * 0.10) - colJoint * 0.12;
        bumpAmt = 0.18; roughness = 0.78 + hash2 * 0.18;
    } else if (matFabric) {
        // Trama tessuto a scacchiera micro + cuciture ogni 4 celle
        float weave = mod(floor(uv.x * 2.0) + floor(uv.y * 2.0), 2.0);
        float seam = smoothstep(0.47, 0.5, abs(fract(uv.x / 4.0) - 0.5));
        pattern = 0.93 + weave * 0.07 - seam * 0.10;
        bumpAmt = 0.08; roughness = 0.92;
    } else if (matMetal) {
        // Metallo spazzolato: striature fini, graffi rari, bassa roughness
        float brush = sin(uv.x * 90.0 + hashCell * 20.0);
        float scratch = smoothstep(0.985, 1.0, sin(uv.y * 7.0 + uv.x * 1.3 + hashCell * 67.0));
        pattern = 0.96 + brush * 0.035 + scratch * 0.18;
        bumpAmt = 0.06; roughness = 0.34 + hash2 * 0.22;
    } else if (matRope) {
        // Corda intrecciata diagonale / cuoio consumato
        float braid = sin((uv.x + uv.y) * 18.0);
        pattern = 0.88 + braid * 0.09;
        bumpAmt = 0.14; roughness = 0.90;
    } else if (matPlaster) {
        // Intonaco: macchie grandi, crepe sottili, sporco a chiazze
        float stain = sin(uv.x * 0.9 + hashCell * 12.0) * sin(uv.y * 1.1 - hashCell * 9.0);
        float crack = smoothstep(0.975, 1.0, sin(uv.x * 4.7 + uv.y * 2.9 + hashCell * 43.0));
        pattern = 0.96 + stain * 0.045 - crack * 0.20;
        bumpAmt = 0.10; roughness = 0.88 + hash2 * 0.10;
    }
    vec3 Nm = normalize(N + (T * (hash - 0.5) + B * (hash2 - 0.5)) * bumpAmt
                        + T * (groove - 0.5) * 0.07);
    vec3 base = fragColor.rgb;
    if (!water) base *= (0.97 + hash * 0.035 + hash2 * 0.025) * pattern;
    base *= 0.985 + groove * 0.03;                        // scanalature cella
    float dirt = smoothstep(0.74, 0.96, hash2) * roughness * 0.20;
    base = mix(base, vec3(0.32, 0.24, 0.16), dirt);     // sporco roughness
    vec3 V = normalize(cameraPosition - fragPosition);
    vec3 sunDir = normalize(sunDirection);
    float diffuse = clamp(dot(Nm, sunDir), 0.0, 1.0);
    float ao = 0.72 + 0.28 * clamp(N.y * 0.5 + 0.5, 0.0, 1.0); // AO adapter
    if (matWood || matStone || matTile || matPlaster) ao *= 0.90 + pattern * 0.10; // AO giunti/venature
    ao *= 0.94 + groove * 0.06;
    // Soft directional shadow: shadow map PCF 3x3, sole lento dinamico
    float shadow = 1.0;
    if (shadowEnabled == 1 && !voidPeak) {
        vec4 lp = lightVP * vec4(fragPosition, 1.0);
        vec3 proj = lp.xyz / lp.w;
        vec2 suv = proj.xy * 0.5 + 0.5; suv.y = 1.0 - suv.y;
        float sdepth = proj.z * 0.5 + 0.5;
        if (suv.x > 0.01 && suv.x < 0.99 && suv.y > 0.01 && suv.y < 0.99 && sdepth < 1.0) {
            float bias = 0.0015 + 0.002 * (1.0 - diffuse);
            float lit = 0.0;
            for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
                float d = texture(shadowMap, suv + vec2(float(dx), float(dy)) / 512.0).r;
                lit += (sdepth - bias <= d) ? 1.0 : 0.0;
            }
            shadow = mix(0.34, 1.0, lit / 9.0);
        }
    }
    // Hemisphere dungeon: cielo caldo dall'alto, rimbalzo viola freddo dal void
    vec3 hemi = mix(vec3(0.62, 0.58, 0.78), vec3(1.08, 0.98, 0.82), clamp(N.y * 0.5 + 0.5, 0.0, 1.0));
    if (foliage) { // stagioni sulle chiome: fioritura, autunno, inverno pallido
        if (season > 1.5 && season < 2.5) base = mix(base, vec3(0.78, 0.42, 0.16), 0.38 + hash2 * 0.30);
        else if (season > 2.5) base = mix(base, vec3(0.72, 0.80, 0.86), 0.34);
        else if (season < 0.5) base = mix(base, vec3(0.92, 0.62, 0.72), smoothstep(0.72, 0.95, hash2) * 0.45);
    }
    base *= ao * hemi * ambientTint * (vec3(0.74) + sunColor * diffuse * 0.40 * shadow);
    // Specular da roughness + planar reflection approssimata acqua/vetri
    vec3 H = normalize(sunDir + V);
    float spec = pow(clamp(dot(Nm, H), 0.0, 1.0), mix(90.0, 8.0, roughness))
               * (1.0 - roughness) * shadow;
    base += vec3(1.0, 0.95, 0.85) * spec * 0.35;
    if (water || glass) {
        float fresnel = pow(1.0 - clamp(dot(N, V), 0.0, 1.0), 3.0);
        vec3 skyReflect = mix(vec3(0.16, 0.30, 0.45), vec3(0.55, 0.72, 0.86), fresnel);
        base = mix(base, skyReflect, 0.22 + fresnel * 0.45);
    }
    if (water) {
        // Acqua v3: onde normali animate (2 treni d'onda), profondita' dal
        // colore (deep piu' scuro), fresnel forte, glitter sole, caustiche,
        // schiuma chiara che pulsa sul bordo (materiale WATER_FOAM).
        vec2 wp = fragPosition.xz;
        float w1 = sin(wp.x * 340.0 + time * 0.85) + sin(wp.y * 290.0 - time * 0.68);
        float w2 = sin((wp.x + wp.y) * 210.0 - time * 1.05);
        vec3 waveN = normalize(vec3(w1 * 0.055 + w2 * 0.035, 1.0, w2 * 0.055 - w1 * 0.03));
        float foamMat = smoothstep(0.72, 0.88, dot(fragColor.rgb, vec3(0.333)));
        if (N.y > 0.7) {
            float fres = pow(1.0 - clamp(dot(waveN, V), 0.0, 1.0), 3.0);
            vec3 deepCol = base * 0.72;
            vec3 skyCol = mix(vec3(0.30, 0.52, 0.72), vec3(0.72, 0.86, 0.96), fres);
            base = mix(deepCol, skyCol, 0.18 + fres * 0.62);
            // glitter: specular stretto sulle creste d'onda
            vec3 Hw = normalize(sunDir + V);
            float glit = pow(clamp(dot(waveN, Hw), 0.0, 1.0), 140.0);
            base += vec3(1.0, 0.97, 0.88) * glit * 0.85 * shadow;
            // caustiche animate
            vec2 cp = wp * 165.0;
            float ca = sin(cp.x + time * 0.75) * sin(cp.y - time * 0.58)
                     + sin((cp.x + cp.y) * 0.7 - time * 0.92);
            ca = pow(clamp(ca * 0.33 + 0.5, 0.0, 1.0), 8.0);
            base += vec3(0.45, 0.75, 0.85) * ca * 0.10;
            // schiuma bordo: bianco pulsante, niente taglio netto
            float foamPulse = 0.75 + 0.25 * sin(time * 0.95 + wp.x * 180.0 + wp.y * 150.0);
            base = mix(base, vec3(0.88, 0.95, 0.98), foamMat * foamPulse * 0.62);
        } else {
            // pareti cascata/colonne: striature verticali che scorrono
            float streak = 0.5 + 0.5 * sin(wp.x * 420.0 + wp.y * 420.0 + fragPosition.y * 60.0 - time * 2.6);
            base = mix(base * 0.8, vec3(0.75, 0.90, 0.98), streak * 0.35 + foamMat * 0.4);
        }
    }
    if (foliage || emissive) {
        // Subsurface scattering approssimato: trasmissione in controluce
        float sss = pow(clamp(dot(V, -sunDir), 0.0, 1.0), 3.0);
        base += fragColor.rgb * sss * (foliage ? 0.22 : 0.30);
    }

    vec3 lit = base;
    if (animBanner) {
        // Pieghe morbide che viaggiano nel telo + emblema oro proceduralmente
        // stabile sulle facce frontali; niente variazione per-pixel casuale.
        float fold = sin(cellPos.x * 2.4 + cellPos.z * 2.4 - cellPos.y * 1.1 + time * 0.95);
        lit *= 0.88 + fold * 0.10;
        vec2 buv = abs(N.z) > 0.5 ? cellPos.xy : cellPos.zy;
        float diamond = abs(fract(buv.x / 5.0) - 0.5) + abs(fract(buv.y / 7.0) - 0.5);
        if (diamond < 0.16) lit = mix(lit, vec3(0.95, 0.72, 0.28), 0.75);
    }
    if (animFall) {
        // Cascata voxel: striature verticali che scorrono verso il basso,
        // schiuma luminosa in basso, riflesso cielo fresnel.
        float streak = 0.5 + 0.5 * sin(cellPos.x * 5.1 + cellPos.z * 5.1
                                       + cellPos.y * 2.2 - time * 2.7);
        float streak2 = 0.5 + 0.5 * sin(cellPos.x * 11.0 - cellPos.z * 9.0
                                        + cellPos.y * 4.0 - time * 4.1);
        vec3 fallCol = mix(vec3(0.20, 0.58, 0.86), vec3(0.78, 0.94, 1.0),
                           streak * 0.55 + streak2 * 0.30);
        float foam = smoothstep(3.5, 0.0, cellPos.y);
        lit = mix(fallCol, vec3(0.92, 0.98, 1.0), foam * 0.55);
    }
    if (animCloud) {
        // Nuvola semitrasparente: rifrazione approssimata con fresnel,
        // bordo luminoso verso il sole, interno viola-azzurro del void.
        float fres = pow(1.0 - clamp(dot(N, V), 0.0, 1.0), 2.0);
        float sunSide = clamp(dot(N, sunDir) * 0.5 + 0.5, 0.0, 1.0);
        // Lastre Minecraft: sopra chiaro, fianchi viola-grigio netti, sotto cupo.
        vec3 cloudCol = mix(vec3(0.29, 0.26, 0.50), vec3(0.57, 0.54, 0.76),
                            0.20 + sunSide * 0.40);
        cloudCol = mix(cloudCol, vec3(0.46, 0.50, 0.74), fres * 0.34);
        float faceShade = N.y > 0.7 ? 1.00 : (N.y < -0.7 ? 0.45 : 0.68);
        lit = cloudCol * faceShade * (0.96 + hash2 * 0.06);
    }
    if (emissive) {
        // Gradiente interno stabile: centro/basso chiaro, bordi saturi.
        // Coordinate cella deterministiche, nessuna variazione temporale.
        vec2 glowUv = vec2(fract(uv.x), fract(cellPos.y));
        float center = smoothstep(0.52, 0.04, abs(glowUv.x - 0.5));
        float lower = smoothstep(1.0, 0.08, glowUv.y);
        float core = center * (0.45 + 0.55 * lower);
        if (windowGlow) {
            vec3 edge = vec3(1.0, 0.52, 0.13);
            vec3 mid = vec3(1.0, 0.72, 0.28);
            vec3 hot = vec3(1.0, 0.93, 0.68);
            lit = mix(edge, mid, smoothstep(0.0, 0.55, core));
            lit = mix(lit, hot, smoothstep(0.48, 1.0, core));
            lit *= 1.18;
        } else if (portalGlow) {
            float band = 0.5 + 0.5 * sin((cellPos.x * 0.72 + cellPos.y * 0.38) * 1.35);
            vec3 edge = vec3(0.43, 0.16, 0.82);
            vec3 mid = vec3(0.66, 0.34, 1.0);
            vec3 hot = vec3(0.94, 0.78, 1.0);
            lit = mix(edge, mid, 0.42 + 0.28 * band);
            lit = mix(lit, hot, core * 0.14);
            lit *= 1.22;
        } else if (warmGlow) {
            lit = mix(vec3(1.0, 0.48, 0.10), vec3(1.0, 0.88, 0.58), core) * 1.22;
        } else {
            lit = base * 1.35 + base * base * 0.35;
        }
    } else {
        // Luce soffusa a gradiente: falloff smoothstep ampio, wrap diffuse
        // per aloni su muri, spill maggiore su pavimenti/scale sotto la luce.
        vec3 acc = vec3(0.0);
        for (int i = 0; i < 16; i++) {
            if (i >= lightCount) break;
            vec3 d = lightPos[i] - fragPosition;
            float dl = length(d);
            float x = clamp(1.0 - dl / max(lightRadius[i], 0.001), 0.0, 1.0);
            float soft = x * x * (3.0 - 2.0 * x);
            float att = soft * (0.68 + 0.32 * soft);
            vec3 L = d / max(dl, 0.001);
            float wrap = 0.34 + 0.66 * clamp(dot(N, L) * 0.5 + 0.5, 0.0, 1.0);
            float floorSpill = (N.y > 0.65)
                ? 0.82 + 0.48 * clamp((lightPos[i].y - fragPosition.y) / max(lightRadius[i], 0.001), 0.0, 1.0)
                : 1.0;
            float wallHalo = (abs(N.y) < 0.35) ? 1.12 : 1.0;
            acc += lightColor[i] * att * wrap * floorSpill * wallHalo;
        }
        lit = lit * (1.0 + acc * lightScale) + acc * lightScale * 0.18;
    }
    // Soft clamp: aloni leggibili senza bruciare a bianco piatto.
    lit = lit / (1.0 + max(lit - vec3(1.0), vec3(0.0)) * 0.38);
    lit = min(lit, vec3(1.0));

    // Stesso gradiente matematico dello sfondo void (render target
    // 1920x1080): la nebbia deve sfumare verso quel colore, non verso un
    // azzurro piatto, altrimenti la silhouette dei coni resta visibile.
    vec2 screenUv = gl_FragCoord.xy / vec2(1920.0, 1080.0);
    float bgT = 1.0 - screenUv.y;
    vec3 bgTop = fogColor * vec3(0.20, 0.16, 0.30);
    vec3 bgHorizon = fogColor;
    vec3 bgBottom = fogColor * vec3(0.24, 0.19, 0.34);
    vec3 background = (bgT < 0.58)
        ? mix(bgTop, bgHorizon, pow(bgT / 0.58, 1.65))
        : mix(bgHorizon, bgBottom, pow((bgT - 0.58) / 0.42, 1.25));
    float haloDist = length((screenUv - vec2(0.5, 0.54)) * vec2(1920.0, 1080.0));
    float halo = clamp(1.0 - haloDist / 1382.0, 0.0, 1.0) * (42.0 / 255.0);
    background = mix(background, fogColor * 1.55, halo);

    if (voidPeak) {
        // Dissolvenza ampia per altezza: base completamente nel void,
        // parte centrale sfumata, cima leggibile. Il discard finale evita
        // il bordo netto della geometria alla base del cono.
        float heightFade = 1.0 - smoothstep(0.03, 0.62, fragPosition.y);
        float fade = clamp(max(heightFade, distanceFog), 0.0, 1.0);
        if (fade > 0.985) discard;
        vec3 color = mix(lit, background, pow(fade, 0.85));
        finalColor = vec4(color, 1.0);
        return;
    }

    // Dissolvenza prima del limite di disegno chunk (6.5 unita'): senza,
    // il terreno lontano termina con un taglio netto nella mappa.
    float drawFade = smoothstep(3.8, 5.9, dist);
    float fogFactor = clamp(max(max(distanceFog, drawFade), heightFog * 0.96) * wisps, 0.0, 0.98);
    vec3 color = mix(lit, background, fogFactor);
    // Color grading dungeon: saturazione controllata, caldo nelle luci,
    // viola nelle ombre, vignetta leggera
    float lum = dot(color, vec3(0.299, 0.587, 0.114));
    color = mix(vec3(lum), color, saturation);
    color *= mix(vec3(0.96, 0.93, 1.05), vec3(1.04, 1.0, 0.94), smoothstep(0.15, 0.85, lum));
    vec2 vigUv = gl_FragCoord.xy / vec2(1920.0, 1080.0) - 0.5;
    color *= 1.0 - dot(vigUv, vigUv) * 0.42;
    float outAlpha = 1.0;
    if (lensPass == 1) {
        // Bordo lente: alpha a gradiente + filo caldo appena percettibile
        float rim = smoothstep(0.62, 0.88, lensT) * (1.0 - smoothstep(0.88, 1.0, lensT));
        color += vec3(1.0, 0.82, 0.55) * rim * 0.07 * lensStrength;
        outAlpha = lensAlpha;
    } else if (animCloud) {
        float fresA = pow(1.0 - clamp(dot(N, V), 0.0, 1.0), 2.0);
        outAlpha = (0.70 + fresA * 0.18) * lensAlpha; // corpose, lente le dissolve
    } else if (animFall) {
        outAlpha = 0.88;
    }
    finalColor = vec4(clamp(color, 0.0, 1.0), outAlpha);
}
)GLSL";


// Shader scatter: vento per istanza (fase in texcoord.x, altezza in .y),
// base ferma, LOD shrink oltre 1,6 unita', fog coerente col terreno.
static const char* SCATTER_VERTEX_SHADER = R"GLSL(
#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
uniform float time;
uniform vec3 cameraPosition;
uniform vec2 windVec;
out vec3 fragPosition;
out vec4 fragColor;
void main()
{
    vec3 base = vertexNormal;
    vec3 pos = vertexPosition;
    float dist = length(cameraPosition - base);
    float lod = 1.0 - smoothstep(1.35, 2.05, dist);
    pos = base + (pos - base) * lod;
    float bendAmt = vertexTexCoord.y * vertexTexCoord.y;
    float sway = sin(time * 0.95 + vertexTexCoord.x
                     + base.x * 13.0 + base.z * 9.0) * 0.010;
    pos.x += sway * windVec.x * bendAmt;
    pos.z += sway * windVec.y * bendAmt;
    fragPosition = (matModel * vec4(pos, 1.0)).xyz;
    fragColor = vertexColor;
    gl_Position = mvp * vec4(pos, 1.0);
}
)GLSL";
static const char* SCATTER_FRAGMENT_SHADER = R"GLSL(
#version 330
in vec3 fragPosition;
in vec4 fragColor;
uniform vec3 cameraPosition;
uniform vec2 lensCenterPx;
uniform vec3 lensPlayerPos;
uniform float lensStrength;
uniform int lensPass;
uniform vec3 ambientTint;
uniform float saturation;
out vec4 finalColor;
void main()
{
    float dist = length(cameraPosition - fragPosition);
    float lensAlpha = 1.0;
    if (lensStrength > 0.001) {
        float playerDist = length(cameraPosition - lensPlayerPos);
        float screenDist = length(gl_FragCoord.xy - lensCenterPx);
        if (dist < playerDist - 0.015 && fragPosition.y > lensPlayerPos.y + 0.003
            && screenDist < 250.0) {
            float t = smoothstep(125.0, 250.0, screenDist);
            lensAlpha = mix(1.0, mix(0.06, 1.0, t), lensStrength);
        }
    }
    if (lensPass == 0 && lensAlpha < 0.985) discard;
    if (lensPass == 1 && lensAlpha >= 0.985) discard;
    float fog = clamp(1.0 - exp(-pow(dist * 0.035, 2.0)), 0.0, 0.98);
    fog = max(fog, smoothstep(3.8, 5.9, dist));
    vec3 color = mix(fragColor.rgb, vec3(92.0, 62.0, 128.0) / 255.0, fog);
    float lum = dot(color, vec3(0.299, 0.587, 0.114));
    color = mix(vec3(lum), color, saturation) * ambientTint * vec3(1.04, 1.0, 0.94);
    vec2 vigUv = gl_FragCoord.xy / vec2(1920.0, 1080.0) - 0.5;
    color *= 1.0 - dot(vigUv, vigUv) * 0.42;
    finalColor = vec4(clamp(color, 0.0, 1.0), lensPass == 1 ? lensAlpha : 1.0);
}
)GLSL";
static const char* DEPTH_VERTEX_SHADER = R"GLSL(
#version 330
in vec3 vertexPosition;
uniform mat4 mvp;
void main() { gl_Position = mvp * vec4(vertexPosition, 1.0); }
)GLSL";
static const char* DEPTH_FRAGMENT_SHADER = R"GLSL(
#version 330
out vec4 finalColor;
void main() { finalColor = vec4(vec3(gl_FragCoord.z), 1.0); }
)GLSL";

// Box micro-voxel per scatter: centro locale in celle, dimensioni in celle.
struct ScatterBox { float x,y,z,sx,sy,sz; Color color; float sway; };
static void scatterVariantBoxes(uint8_t v, std::vector<ScatterBox>& out) {
    auto snap8=[](float v){ return roundf(v*8.0f)/8.0f; };
    auto B=[&](float x,float y,float z,float sx,float sy,float sz,Color c,float sway){
        // Scatter naturale sulla stessa griglia micro-voxel 1/8 dei prop piccoli.
        out.push_back(ScatterBox{snap8(x),snap8(y),snap8(z),
            std::max(0.125f,snap8(sx)),std::max(0.125f,snap8(sy)),std::max(0.125f,snap8(sz)),c,sway}); };
    Color g1={64,140,50,255}, g2={96,168,58,255}, g3={40,104,42,255};
    Color stem={48,110,46,255}, wood={112,76,44,255}, stone={132,120,108,255};
    switch(v){
      case 0: case 1: case 2: case 23: {
        float h=(v==1)?3.1f:((v==2)?2.2f:1.8f);
        Color c=(v==2)?Color{196,168,92,255}:g1;
        for(int i=0;i<6;i++){ float a=i*1.047f;
            B(cosf(a)*.62f,h*.5f,sinf(a)*.62f,.52f,h,.52f,(i%2)?g2:c,1.f); }
        if(v==23){ B(0,2.3f,0,.3f,1.4f,.3f,stem,1.f);
            B(0,3.1f,0,.9f,.45f,.9f,Color{238,132,182,255},1.f); }
        break; }
      case 3: B(0,.8f,0,.3f,1.6f,.3f,stem,1.f);
        B(-.6f,1.7f,0,1.f,.35f,1.f,g2,1.f); B(.6f,1.8f,.3f,1.f,.35f,1.f,g1,1.f);
        B(0,1.9f,-.6f,1.f,.35f,1.f,g2,1.f); break;
      case 4: for(int i=0;i<6;i++){ float a=i*1.047f;
            for(int s=0;s<3;s++) B(cosf(a)*(.4f+s*.55f),.7f+s*.75f,sinf(a)*(.4f+s*.55f),
                                   .8f,.3f,.8f,(s%2)?g2:g3,1.f); } break;
      case 5: case 6: case 7: case 8: case 9: {
        Color petal[5]={{214,64,62,255},{240,206,74,255},{150,92,210,255},{236,236,228,255},{238,132,182,255}};
        B(0,1.1f,0,.32f,2.2f,.32f,stem,1.f);
        B(-.55f,1.f,0,.9f,.3f,.55f,g2,1.f);
        B(0,2.45f,0,1.55f,.6f,1.55f,petal[v-5],1.f);
        B(0,2.75f,0,.55f,.35f,.55f,Color{250,214,92,255},1.f);
        break; }
      case 10: case 11:
        for(int dy=0;dy<3;dy++) for(int dz=-1;dz<=1;dz++) for(int dx=-1;dx<=1;dx++){
            if(dy==2&&abs(dx)+abs(dz)>1) continue;
            B(dx*1.05f,.75f+dy*1.05f,dz*1.05f,1.15f,1.15f,1.15f,
              ((dx+dz+dy)%3==0)?g2:g3,.35f); }
        if(v==11){ B(-1.2f,2.2f,-1.2f,.5f,.5f,.5f,Color{206,52,58,255},.35f);
                   B(1.2f,1.6f,1.1f,.5f,.5f,.5f,Color{206,52,58,255},.35f);
                   B(.2f,3.2f,-.8f,.5f,.5f,.5f,Color{206,52,58,255},.35f); }
        break;
      case 12: B(0,.4f,0,2.2f,.8f,1.7f,stone,0.f); B(.4f,.9f,.2f,1.3f,.5f,1.1f,Color{158,158,154,255},0.f); break;
      case 13: B(-.8f,.55f,0,1.5f,1.1f,1.4f,stone,0.f); B(.85f,.75f,.3f,1.6f,1.5f,1.5f,Color{126,126,124,255},0.f);
               B(.1f,1.45f,-.4f,1.2f,.9f,1.1f,Color{158,158,154,255},0.f); break;
      case 14: B(0,.65f,0,2.f,1.3f,1.8f,stone,0.f); B(-.4f,1.4f,.2f,1.4f,.45f,1.2f,Color{76,140,70,255},0.f); break;
      case 15: B(0,.55f,0,.55f,1.1f,.55f,Color{238,226,200,255},.2f);
               B(0,1.35f,0,1.6f,.65f,1.6f,Color{204,58,52,255},.2f); break;
      case 16: for(int i=0;i<3;i++){ float ox=(i-1)*.9f;
               B(ox,.5f,(i%2)*.5f,.45f,1.f,.45f,Color{220,240,230,255},.2f);
               B(ox,1.2f,(i%2)*.5f,1.1f,.55f,1.1f,Color{84,214,196,255},.2f); } break;
      case 17: for(int i=0;i<5;i++) B(cosf(i*1.7f)*.9f,.16f,sinf(i*1.7f)*.9f,1.f,.3f,.8f,
                    (i%2)?Color{196,116,52,255}:Color{214,160,64,255},0.f); break;
      case 18: for(int i=0;i<4;i++) B(-1.2f+i*.8f,.28f,(i%2)*.35f,.85f,.45f,.45f,wood,0.f); break;
      case 19: for(int i=0;i<4;i++) B(cosf(i*1.9f)*.8f,.2f,sinf(i*1.9f)*.8f,1.2f,.4f,1.f,Color{70,136,66,255},0.f); break;
      case 20: for(int i=0;i<5;i++){ float ox=(i-2)*.55f;
               B(ox,1.9f,(i%2)*.5f,.3f,3.8f,.3f,Color{92,156,84,255},1.f);
               B(ox,4.f,(i%2)*.5f,.5f,.9f,.5f,Color{128,92,58,255},1.f); } break;
      case 21: for(int i=0;i<5;i++){ float ox=(i-2)*.6f;
               B(ox,1.5f,(i%2)*.5f,.3f,3.f,.3f,Color{206,178,84,255},1.f);
               B(ox,3.35f,(i%2)*.5f,.65f,1.f,.65f,Color{232,196,96,255},1.f); } break;
      case 22: B(0,.6f,0,.3f,1.2f,.3f,stem,1.f);
               B(-.55f,1.35f,0,1.f,.35f,.7f,g2,1.f); B(.55f,1.5f,0,1.f,.35f,.7f,g1,1.f); break;
      default: B(0,.8f,0,1.f,1.6f,1.f,g1,1.f); break;
    }
}
// Mesh scatter di un chunk (posizioni mondo, culling per chunk in draw)
static Mesh buildScatterChunkMesh(int cx, int cz, int& outInstances) {
    std::vector<float> verts, norms, uvs;
    std::vector<unsigned char> cols;
    std::vector<unsigned short> idxs;
    outInstances = 0;
    float x0 = cx * CHUNK_SIZE * CUBE_SIZE, x1 = x0 + CHUNK_SIZE * CUBE_SIZE;
    float z0 = cz * CHUNK_SIZE * CUBE_SIZE, z1 = z0 + CHUNK_SIZE * CUBE_SIZE;
    std::vector<ScatterBox> boxes;
    for (const ScatterInstance& inst : gScatter) {
        if (inst.base.x < x0 || inst.base.x >= x1 || inst.base.z < z0 || inst.base.z >= z1) continue;
        outInstances++;
        boxes.clear(); scatterVariantBoxes(inst.variant, boxes);
        // Lame/steli alti: segmenti 1/8 rastremati e sfalsati, non un palo unico.
        std::vector<ScatterBox> expanded;
        for (const ScatterBox& b0 : boxes) {
            if (b0.sy > 1.25f && b0.sx <= 0.625f && b0.sz <= 0.625f && b0.sway > 0.0f) {
                int seg = std::max(3, (int)roundf(b0.sy / 0.625f));
                for (int i = 0; i < seg; i++) {
                    float t = (float)i / (float)seg;
                    ScatterBox b = b0;
                    b.y = b0.y - b0.sy * 0.5f + b0.sy * (t + 0.5f / (float)seg);
                    b.sy = b0.sy / (float)seg;
                    float taper = 1.0f - t * 0.55f;
                    b.sx = std::max(0.125f, roundf(b0.sx * taper * 8.0f) / 8.0f);
                    b.sz = std::max(0.125f, roundf(b0.sz * taper * 8.0f) / 8.0f);
                    b.x += roundf(t * t * 2.0f) / 8.0f;
                    expanded.push_back(b);
                }
            } else expanded.push_back(b0);
        }
        for (const ScatterBox& b : expanded) {
            float cs = CUBE_SIZE * inst.scale;
            Vector3 c = { inst.base.x + b.x * cs, inst.base.y + b.y * cs, inst.base.z + b.z * cs };
            float hx = b.sx * cs * .5f, hy = b.sy * cs * .5f, hz = b.sz * cs * .5f;
            float heightF = std::clamp((b.y + b.sy * .5f) / 3.2f, 0.f, 1.f) * b.sway;
            static const float corner[8][3] = {{-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},
                                               {-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1}};
            static const int faceIdx[6][4] = {{0,1,2,3},{5,4,7,6},{4,0,3,7},{1,5,6,2},{3,2,6,7},{4,5,1,0}};
            static const float shade[6] = {.82f,.88f,.86f,.92f,1.f,.62f};
            for (int f=0;f<6;f++) {
                unsigned short baseIdx = (unsigned short)(verts.size()/3);
                const int order[6]={0,1,2,0,2,3};
                for(int k=0;k<6;k++) idxs.push_back(baseIdx+(unsigned short)order[k]);
                for(int k=0;k<4;k++){
                    const float* cn = corner[faceIdx[f][k]];
                    verts.push_back(c.x+cn[0]*hx); verts.push_back(c.y+cn[1]*hy); verts.push_back(c.z+cn[2]*hz);
                    norms.push_back(inst.base.x); norms.push_back(inst.base.y); norms.push_back(inst.base.z);
                    uvs.push_back(inst.phase); uvs.push_back(heightF * (cn[1]>0?1.f:.35f));
                    cols.push_back((unsigned char)std::clamp(b.color.r*shade[f],0.f,255.f));
                    cols.push_back((unsigned char)std::clamp(b.color.g*shade[f],0.f,255.f));
                    cols.push_back((unsigned char)std::clamp(b.color.b*shade[f],0.f,255.f));
                    cols.push_back(255);
                }
            }
        }
    }
    Mesh m = {0};
    if (!verts.empty()) {
        m.vertexCount = (int)(verts.size()/3);
        m.triangleCount = (int)(idxs.size()/3);
        m.vertices=(float*)MemAlloc(verts.size()*sizeof(float)); memcpy(m.vertices,verts.data(),verts.size()*sizeof(float));
        m.normals=(float*)MemAlloc(norms.size()*sizeof(float)); memcpy(m.normals,norms.data(),norms.size()*sizeof(float));
        m.texcoords=(float*)MemAlloc(uvs.size()*sizeof(float)); memcpy(m.texcoords,uvs.data(),uvs.size()*sizeof(float));
        m.colors=(unsigned char*)MemAlloc(cols.size()); memcpy(m.colors,cols.data(),cols.size());
        m.indices=(unsigned short*)MemAlloc(idxs.size()*sizeof(unsigned short)); memcpy(m.indices,idxs.data(),idxs.size()*sizeof(unsigned short));
        UploadMesh(&m,false);
    }
    return m;
}


// ----------------------------------------------------------------------------
// Geometria prop piccoli: template voxelizzati a 1/8, LOD a 1/4.
// Unita' locale = 1/8 di cella terreno. Le forme sono operazioni solide
// (box/ellissoide/cilindro/cono) campionate sulla griglia micro-voxel:
// niente sprite, niente modelli esterni. Facce esposte fuse con greedy
// meshing per piano/colore/sway; mesh finali separate per chunk near/far.
// ----------------------------------------------------------------------------
struct SmallOp { int type; float x,y,z,sx,sy,sz; Color color; float sway; };
static void smallPropOps(uint8_t v, std::vector<SmallOp>& out) {
    auto B=[&](float x,float y,float z,float sx,float sy,float sz,Color c,float sw=0.0f){
        out.push_back(SmallOp{0,x,y,z,sx,sy,sz,c,sw}); };
    auto E=[&](float x,float y,float z,float rx,float ry,float rz,Color c,float sw=0.0f){
        out.push_back(SmallOp{1,x,y,z,rx,ry,rz,c,sw}); };
    auto C=[&](float x,float y,float z,float r,float h,Color c,float sw=0.0f){
        out.push_back(SmallOp{2,x,y,z,r,h,r,c,sw}); };
    auto K=[&](float x,float y,float z,float r0,float h,float r1,Color c,float sw=0.0f){
        out.push_back(SmallOp{3,x,y,z,r0,h,r1,c,sw}); };
    auto blade=[&](float x,float z,float h,float lean,Color c){
        for(int i=0;i<4;i++){ float t=(float)i/4.0f;
            B(x+lean*t*t, h*(t+0.125f), z, 2.0f-t, h/4.0f+0.5f, 2.0f-t, c, 1.0f); } };
    auto flowerHead=[&](float y,Color petal){
        for(int i=0;i<6;i++){ float a=i*1.047f;
            E(cosf(a)*4.2f,y,sinf(a)*4.2f,3.2f,1.5f,3.2f,petal,1.0f); }
        E(0,y+1.2f,0,2.6f,1.8f,2.6f,Color{250,214,92,255},1.0f);
        E(0,y+2.4f,0,1.4f,1.0f,1.4f,Color{214,146,52,255},1.0f); };
    Color leaf={62,142,54,255}, leafL={104,176,66,255}, leafD={38,104,46,255};
    Color stem={48,112,48,255}, wood={126,84,48,255}, woodD={88,58,36,255};
    Color stone={138,128,114,255}, stoneD={104,96,88,255}, iron={62,64,72,255};
    Color brass={196,148,64,255}, clay={176,96,62,255};
    switch(v){
      case SP_CARROT:
        E(0,1,0,7,2,7,Color{92,62,40,255}); K(0,4,0,4.2f,6,2.2f,Color{238,122,36,255});
        C(0,4.5f,0,4.35f,1.1f,Color{196,88,30,255}); C(0,6.5f,0,3.2f,1.0f,Color{196,88,30,255});
        for(int i=0;i<6;i++){ float a=i*1.047f; blade(cosf(a)*2.2f,sinf(a)*2.2f,13,cosf(a)*4.0f,(i%2)?leafL:leaf); }
        break;
      case SP_PUMPKIN:
        E(0,7,0,9,7,9,Color{232,116,32,255});
        for(int i=0;i<8;i++){ float a=i*0.785f;
            B(cosf(a)*8.2f,7,sinf(a)*8.2f,2.2f,11,2.2f,Color{198,88,26,255}); }
        E(0,13.5f,0,4,1.8f,4,Color{244,140,44,255});
        B(0,15.5f,0,3,4,3,Color{74,112,48,255}); B(2,17.5f,0,4,2,2,Color{92,132,54,255});
        break;
      case SP_WHEAT:
        for(int i=0;i<7;i++){ float x=(i%3-1)*4.0f,z=(i/3-1)*4.0f;
            C(x,11,z,1.0f,22,Color{206,178,84,255},1.0f);
            for(int g=0;g<5;g++) E(x+(g%2?2.0f:-2.0f),17+g*2.2f,z,2.2f,2.8f,2.2f,
                (g%2)?Color{232,196,96,255}:Color{218,178,78,255},1.0f); }
        break;
      case SP_CABBAGE:
        E(0,5,0,9,5,9,leafD); E(0,7,0,7.5f,5,7.5f,leaf);
        for(int i=0;i<6;i++){ float a=i*1.047f; E(cosf(a)*6,8,sinf(a)*6,4,3,4,(i%2)?leafL:leaf); }
        E(0,10,0,4.5f,3.5f,4.5f,Color{168,214,128,255}); E(0,12,0,2.5f,2,2.5f,Color{196,230,154,255});
        break;
      case SP_FLOWER_RED: case SP_FLOWER_YELLOW: case SP_FLOWER_PURPLE: case SP_FLOWER_PINK: {
        Color petal = v==SP_FLOWER_RED?Color{218,62,58,255}:v==SP_FLOWER_YELLOW?Color{244,206,70,255}:
                      v==SP_FLOWER_PURPLE?Color{156,94,216,255}:Color{242,136,186,255};
        C(0,9,0,1.2f,18,stem,1.0f);
        E(-4,7,0,4.5f,1.4f,2.4f,leafL,1.0f); E(4,10,1,4.5f,1.4f,2.4f,leaf,1.0f);
        flowerHead(19,petal); break; }
      case SP_GRASS: case SP_GRASS_TALL: case SP_DRY_GRASS: {
        float h=v==SP_GRASS_TALL?24.0f:16.0f;
        Color c=v==SP_DRY_GRASS?Color{198,170,94,255}:leaf;
        for(int i=0;i<9;i++){ float a=i*0.698f;
            blade(cosf(a)*4.5f,sinf(a)*4.5f,h*(0.72f+0.08f*(i%4)),cosf(a)*4.0f,(i%3==0)?leafL:c); }
        break; }
      case SP_FERN:
        for(int i=0;i<7;i++){ float a=i*0.897f;
            for(int s2=0;s2<4;s2++){ float r=2.5f+s2*3.0f;
                E(cosf(a)*r,4+s2*3.2f,sinf(a)*r,3.4f-s2*0.4f,1.2f,3.4f-s2*0.4f,(s2%2)?leafL:leafD,1.0f); } }
        break;
      case SP_BUSH: case SP_BERRY_BUSH:
        E(0,8,0,10,8,10,leafD,0.35f); E(-5,12,-3,7,6,7,leaf,0.35f);
        E(5,13,3,7,6,7,leafL,0.35f); E(0,17,0,6,5,6,leaf,0.35f);
        if(v==SP_BERRY_BUSH) for(int i=0;i<12;i++){ float a=i*1.7f;
            E(cosf(a)*8.5f,8+(i%5)*3.0f,sinf(a)*8.5f,1.7f,1.7f,1.7f,Color{214,48,58,255},0.35f); }
        break;
      case SP_MUSHROOM: case SP_MUSHROOM_GLOW:
        K(0,5,0,3.4f,10,2.4f,Color{238,226,200,255},0.2f);
        E(0,12,0,8,4.5f,8,v==SP_MUSHROOM_GLOW?Color{84,224,204,255}:Color{206,58,52,255},0.2f);
        E(-3,15,-2,2,1.2f,2,Color{248,240,220,255},0.2f); E(3.5f,14.5f,2,1.6f,1.1f,1.6f,Color{248,240,220,255},0.2f);
        E(6,7,4,3.5f,2.5f,3.5f,v==SP_MUSHROOM_GLOW?Color{84,224,204,255}:Color{206,58,52,255},0.2f);
        break;
      case SP_STONES: case SP_MOSS_STONE:
        E(-4,3,0,6,3.5f,5,stone); E(4.5f,4,2,5.5f,4.5f,5,stoneD); E(0,7,-2,4.5f,3,4,Color{158,150,138,255});
        if(v==SP_MOSS_STONE){ E(-3,6.5f,0,5,1.6f,4,leaf); E(4,8,2,4,1.5f,3.5f,leafL); }
        break;
      case SP_LEAVES:
        for(int i=0;i<9;i++){ float a=i*1.35f;
            E(cosf(a)*(3+(i%3)*3),0.8f,sinf(a)*(3+(i%3)*3),3.6f,0.9f,2.6f,
              (i%3==0)?Color{214,160,64,255}:(i%3==1)?Color{196,116,52,255}:Color{168,92,44,255}); }
        break;
      case SP_TWIG:
        for(int i=0;i<7;i++) B(-9+i*3,1.2f,(i%2)*2.0f-1,3.6f,2.2f,2.2f,woodD);
        B(2,3,2,2,5,2,wood); B(5,5,3,5,2,2,wood);
        break;
      case SP_MOSS:
        for(int i=0;i<8;i++){ float a=i*1.13f;
            E(cosf(a)*(2+(i%3)*3),1.0f,sinf(a)*(2+(i%3)*3),4.2f,1.3f,3.6f,(i%2)?leafL:leaf); }
        break;
      case SP_LANTERN:
        C(0,1,0,5.5f,2,iron); C(0,3,0,4.6f,2,brass);
        C(0,10,0,4.2f,12,Color{255,196,96,255},0.25f);
        E(0,10,0,2.4f,4.2f,2.4f,Color{255,232,160,255},0.25f);
        for(int i=0;i<4;i++){ float a=i*1.571f+0.785f;
            B(cosf(a)*4.8f,10,sinf(a)*4.8f,1.8f,14,1.8f,iron,0.25f); }
        C(0,17,0,5.8f,2,iron); K(0,20,0,5.8f,4,2.2f,iron);
        for(int i=0;i<5;i++){ float a=3.14159f*(float)i/4.0f;
            B(cosf(a)*4.5f,22+sinf(a)*4.5f,0,1.8f,1.8f,1.8f,iron,0.25f); }
        break;
      case SP_TORCH:
        C(0,8,0,2.2f,16,woodD); C(0,13,0,3.0f,3,Color{150,104,62,255});
        E(0,18,0,3.8f,5.5f,3.8f,Color{244,128,36,255},0.6f);
        E(0,20,0,2.3f,4.2f,2.3f,Color{255,196,72,255},0.6f);
        E(0,22.5f,0,1.2f,2.6f,1.2f,Color{255,236,160,255},0.6f);
        break;
      case SP_CANDLE:
        C(0,1,0,5,2,brass); C(0,7,0,3.2f,12,Color{244,234,210,255});
        E(2.8f,10,1,1.4f,3.5f,1.4f,Color{244,234,210,255});
        B(0,13.5f,0,1,2,1,iron);
        E(0,17,0,2.2f,4.2f,2.2f,Color{255,196,72,255},0.7f);
        E(0,18.5f,0,1.1f,2.6f,1.1f,Color{255,240,176,255},0.7f);
        break;
      case SP_BOTTLE: case SP_POTION: {
        Color glass=v==SP_POTION?Color{178,82,226,255}:Color{62,142,112,255};
        C(0,6,0,4.6f,12,glass); K(0,14,0,4.6f,4,1.8f,glass);
        C(0,18,0,1.8f,5,glass); C(0,21,0,2.1f,2.5f,Color{190,150,96,255});
        B(0,7,-4.2f,5.5f,6,1.2f,Color{240,226,192,255});
        E(-2,8,-3.5f,1.2f,4,1.2f,Color{220,248,238,255});
        break; }
      case SP_JAR:
        E(0,7,0,6.2f,7,6.2f,clay); C(0,13.5f,0,4.4f,3,clay);
        C(0,15.5f,0,5.0f,2,woodD); E(0,17,0,2,1.6f,2,brass);
        B(0,7,-5.8f,6,5,1.2f,Color{232,204,164,255});
        break;
      case SP_BOOKS: {
        Color cov[3]={{168,52,58,255},{52,96,160,255},{64,140,92,255}};
        for(int i=0;i<3;i++){ float x=(i-1)*4.6f;
            B(x,7,(i%2)*1.5f,4.2f,14-i*1.5f,10,cov[i]);
            B(x,7,(i%2)*1.5f-5.2f,3.4f,12-i*1.5f,1.0f,Color{244,236,214,255});
            B(x,11,(i%2)*1.5f,4.5f,1.4f,10.4f,brass); }
        break; }
      case SP_TOOL:
        for(int i=0;i<7;i++) B(-6+i*2.0f,2+i*2.4f,0,2.6f,3.4f,2.6f,wood);
        B(7,18,0,11,2.6f,2.6f,iron); B(11,16,0,2.6f,6,2.6f,iron); B(3,16,0,2.6f,6,2.6f,iron);
        break;
      case SP_PRODUCE_CRATE: case SP_CRATE:
        B(0,6,0,17,12,13,wood);
        for(int sx=-1;sx<=1;sx+=2) for(int sz=-1;sz<=1;sz+=2)
            B(sx*8,6,sz*6,2.4f,13,2.4f,woodD);
        B(0,11.5f,-6.2f,17.6f,2.2f,1.8f,woodD); B(0,2,-6.2f,17.6f,2.2f,1.8f,woodD);
        for(int i=0;i<5;i++) B(-6+i*3,6,-6.4f,1.8f,10,1.2f,(i%2)?woodD:wood);
        if(v==SP_PRODUCE_CRATE) for(int i=0;i<8;i++)
            E(-6+(i%4)*4.0f,13.5f,-3+(i/4)*6.0f,2.7f,2.7f,2.7f,
              (i%3==0)?Color{214,52,52,255}:(i%3==1)?Color{244,170,52,255}:leafL);
        break;
      case SP_SACK:
        E(0,7,0,8,7.5f,7,Color{196,168,124,255}); E(0,13,0,5,4,4.5f,Color{210,182,138,255});
        C(0,15.5f,0,3.4f,2.2f,Color{150,104,62,255}); E(0,18,0,3,2.6f,3,Color{196,168,124,255});
        B(0,8,-6.8f,7,5,1.2f,Color{168,64,58,255});
        break;
      case SP_BARREL:
        C(0,3,0,7.2f,6,wood); C(0,9,0,8.6f,7,wood); C(0,15,0,7.2f,6,wood);
        C(0,18.5f,0,7.4f,1.6f,woodD);
        C(0,4,0,7.7f,1.8f,iron); C(0,14,0,8.1f,1.8f,iron);
        for(int i=0;i<6;i++){ float a=i*1.047f; B(cosf(a)*8.2f,9,sinf(a)*8.2f,1.6f,16,1.6f,woodD); }
        break;
      case SP_CRYSTAL_CYAN: case SP_CRYSTAL_PURPLE: {
        Color cr=v==SP_CRYSTAL_CYAN?Color{84,224,232,255}:Color{178,102,248,255};
        E(0,2,0,8,2.5f,7,stoneD);
        for(int i=0;i<5;i++){ float x=(i%3-1)*4.5f,z=(i/3)*4.0f-2,h=10+(i%3)*4;
            for(int s2=0;s2<4;s2++){ float t=s2/4.0f;
                E(x+(i-2)*t*1.8f,3+h*(t+0.125f),z,3.4f-t*2.2f,h/4.0f,3.4f-t*2.2f,cr); } }
        break; }
      case SP_FLOWER_POT:
        K(0,5,0,4.2f,10,6.2f,clay); C(0,10.5f,0,6.8f,2.4f,Color{196,110,72,255});
        C(0,11.5f,0,5.8f,1.4f,Color{92,62,40,255});
        C(0,15,0,1.1f,8,stem,0.7f); E(-3.5f,15,0,3.8f,1.3f,2.2f,leafL,0.7f);
        flowerHead(20,Color{242,136,186,255});
        break;
      case SP_BUCKET:
        K(0,6,0,5.2f,12,7.0f,Color{128,136,144,255});
        C(0,12.5f,0,7.3f,1.8f,iron); C(0,11.8f,0,6.2f,1.2f,Color{72,164,220,255});
        for(int i=0;i<7;i++){ float a=3.14159f*(float)i/6.0f;
            B(cosf(a)*6.8f,13+sinf(a)*6.0f,0,1.6f,1.6f,1.6f,iron); }
        break;
      case SP_ROPE:
        for(int layer=0;layer<3;layer++) for(int i=0;i<10;i++){ float a=i*0.628f;
            E(cosf(a)*5.5f,1.8f+layer*3.0f,sinf(a)*5.5f,2.6f,1.8f,2.6f,
              (i%2)?Color{190,156,104,255}:Color{164,128,82,255}); }
        for(int i=0;i<4;i++) B(7+i*2.4f,1.5f,4+i*1.2f,3,2,2,Color{190,156,104,255});
        break;
      case SP_BREAD:
        E(0,4.5f,0,9,4.5f,5.5f,Color{216,156,76,255});
        E(0,7.5f,0,7.5f,2.6f,4.5f,Color{232,178,96,255});
        for(int i=0;i<3;i++) B(-4+i*4.0f,9.2f,0,1.6f,1.2f,6.5f,Color{248,220,168,255});
        break;
      case SP_REEDS:
        for(int i=0;i<8;i++){ float x=(i%4-1.5f)*3.4f,z=(i/4-0.5f)*4.0f;
            C(x,13,z,1.0f,26,Color{92,156,84,255},1.0f);
            if(i%2==0) C(x,28,z,1.9f,7,Color{128,92,58,255},1.0f);
            else blade(x,z,24,x*0.5f,leafL); }
        break;
      case SP_CLOVER:
        for(int i=0;i<5;i++){ float x=(i%3-1)*4.0f,z=(i/3)*4.0f-2;
            C(x,5,z,0.8f,10,stem,1.0f);
            for(int j=0;j<3;j++){ float a=j*2.094f;
                E(x+cosf(a)*2.6f,10.5f,z+sinf(a)*2.6f,2.8f,1.2f,2.8f,(j%2)?leafL:leaf,1.0f); } }
        break;
      case SP_SEEDLING:
        E(0,1,0,6,1.8f,6,Color{92,62,40,255}); C(0,6,0,1.1f,12,stem,1.0f);
        E(-4,12,0,4.6f,1.5f,2.6f,leafL,1.0f); E(4,14,1,4.6f,1.5f,2.6f,leaf,1.0f);
        E(0,16,-3,3.2f,1.4f,4.2f,leafL,1.0f);
        break;
      default:
        E(0,6,0,6,6,6,leaf); break;
    }
}
struct SmallFace {
    float c[4][3]; Color color; float sway; float shade;
};
static std::vector<SmallFace> gSmallTemplateNear[SP_VARIANT_COUNT];
static std::vector<SmallFace> gSmallTemplateFar[SP_VARIANT_COUNT];
static bool gSmallTemplatesBuilt = false;
static bool smallOpContains(const SmallOp& o,float x,float y,float z){
    float dx=x-o.x,dy=y-o.y,dz=z-o.z;
    if(o.type==0) return fabsf(dx)<=o.sx*0.5f && fabsf(dy)<=o.sy*0.5f && fabsf(dz)<=o.sz*0.5f;
    if(o.type==1){ float q=(dx*dx)/(o.sx*o.sx)+(dy*dy)/(o.sy*o.sy)+(dz*dz)/(o.sz*o.sz); return q<=1.0f; }
    if(o.type==2) return fabsf(dy)<=o.sy*0.5f && dx*dx+dz*dz<=o.sx*o.sx;
    float t=std::clamp((y-(o.y-o.sy*0.5f))/std::max(0.001f,o.sy),0.0f,1.0f);
    float r=o.sx+(o.sz-o.sx)*t;
    return fabsf(dy)<=o.sy*0.5f && dx*dx+dz*dz<=r*r;
}
static std::vector<SmallFace> buildSmallTemplate(uint8_t variant,int div){
    std::vector<SmallOp> ops; smallPropOps(variant,ops);
    float mn[3]={1e9f,0.0f,1e9f},mx[3]={-1e9f,0.0f,-1e9f};
    for(const SmallOp&o:ops){
        float rx=(o.type==0)?o.sx*0.5f:std::max(o.sx,o.sz);
        float rz=(o.type==0)?o.sz*0.5f:std::max(o.sx,o.sz);
        float ry=(o.type==1)?o.sy:o.sy*0.5f;
        mn[0]=std::min(mn[0],o.x-rx); mx[0]=std::max(mx[0],o.x+rx);
        mn[2]=std::min(mn[2],o.z-rz); mx[2]=std::max(mx[2],o.z+rz);
        mx[1]=std::max(mx[1],o.y+ry);
    }
    int step=(div==SMALL_PROP_DIV)?1:2; // 1/8 perto, 1/4 LOD
    int org[3]={(int)floorf(mn[0]),0,(int)floorf(mn[2])};
    int dim[3]={(int)ceilf((mx[0]-org[0])/step),(int)ceilf(mx[1]/step),(int)ceilf((mx[2]-org[2])/step)};
    struct Cell{bool solid=false;Color color{0,0,0,255};float sway=0;};
    std::vector<Cell> cells((size_t)dim[0]*dim[1]*dim[2]);
    auto cidx=[&](int x,int y,int z){return ((size_t)y*dim[2]+z)*dim[0]+x;};
    for(int y=0;y<dim[1];y++)for(int z=0;z<dim[2];z++)for(int x=0;x<dim[0];x++){
        float px=org[0]+(x+0.5f)*step,py=(y+0.5f)*step,pz=org[2]+(z+0.5f)*step;
        Cell cell;
        for(const SmallOp&o:ops) if(smallOpContains(o,px,py,pz)){
            cell.solid=true;cell.color=o.color;cell.sway=o.sway; }
        cells[cidx(x,y,z)]=cell;
    }
    std::vector<SmallFace> faces;
    static const int dirs[6][3]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    static const float shades[6]={0.88f,0.78f,1.0f,0.55f,0.92f,0.82f};
    // Greedy por eixo/direcao/plano, retangulos do mesmo colore/sway.
    for(int axis=0;axis<3;axis++) for(int sgn=-1;sgn<=1;sgn+=2){
        int dirIdx=axis*2+(sgn>0?0:1);
        int uAxis=(axis==0)?2:0, vAxis=(axis==1)?2:1;
        for(int plane=0;plane<dim[axis];plane++){
            std::vector<int> grid((size_t)dim[uAxis]*dim[vAxis],-1);
            for(int v=0;v<dim[vAxis];v++)for(int u=0;u<dim[uAxis];u++){
                int co[3]; co[axis]=plane; co[uAxis]=u; co[vAxis]=v;
                if(!cells[cidx(co[0],co[1],co[2])].solid) continue;
                int nc[3]={co[0]+dirs[dirIdx][0],co[1]+dirs[dirIdx][1],co[2]+dirs[dirIdx][2]};
                bool exposed=nc[0]<0||nc[1]<0||nc[2]<0||nc[0]>=dim[0]||nc[1]>=dim[1]||nc[2]>=dim[2]
                    ||!cells[cidx(nc[0],nc[1],nc[2])].solid;
                if(exposed) grid[(size_t)v*dim[uAxis]+u]=(int)cidx(co[0],co[1],co[2]);
            }
            std::vector<uint8_t> used(grid.size(),0);
            for(int v=0;v<dim[vAxis];v++)for(int u=0;u<dim[uAxis];u++){
                size_t gi=(size_t)v*dim[uAxis]+u;
                if(grid[gi]<0||used[gi]) continue;
                const Cell& cell=cells[grid[gi]];
                int w=1;
                while(u+w<dim[uAxis]){ size_t ni=(size_t)v*dim[uAxis]+u+w;
                    if(used[ni]||grid[ni]<0)break;
                    const Cell& n=cells[grid[ni]];
                    if(n.color.r!=cell.color.r||n.color.g!=cell.color.g||n.color.b!=cell.color.b||n.sway!=cell.sway)break;
                    w++; }
                int h=1; bool grow=true;
                while(v+h<dim[vAxis]&&grow){
                    for(int uu=u;uu<u+w;uu++){ size_t ni=(size_t)(v+h)*dim[uAxis]+uu;
                        if(used[ni]||grid[ni]<0){grow=false;break;}
                        const Cell& n=cells[grid[ni]];
                        if(n.color.r!=cell.color.r||n.color.g!=cell.color.g||n.color.b!=cell.color.b||n.sway!=cell.sway){grow=false;break;} }
                    if(grow)h++;
                }
                for(int vv=v;vv<v+h;vv++)for(int uu=u;uu<u+w;uu++)used[(size_t)vv*dim[uAxis]+uu]=1;
                float lo[3],hi[3];
                lo[axis]=(sgn>0)?org[axis]+(plane+1)*step:org[axis]+plane*step;
                if(axis==1)lo[axis]=(sgn>0)?(plane+1)*step:plane*step;
                hi[axis]=lo[axis];
                lo[uAxis]=org[uAxis]+u*step; hi[uAxis]=org[uAxis]+(u+w)*step;
                lo[vAxis]=(vAxis==1)?v*step:org[vAxis]+v*step;
                hi[vAxis]=(vAxis==1)?(v+h)*step:org[vAxis]+(v+h)*step;
                static const float unit[6][4][3]={
                    {{1,0,1},{1,0,0},{1,1,0},{1,1,1}},
                    {{0,0,0},{0,0,1},{0,1,1},{0,1,0}},
                    {{0,1,1},{1,1,1},{1,1,0},{0,1,0}},
                    {{0,0,0},{1,0,0},{1,0,1},{0,0,1}},
                    {{0,0,1},{1,0,1},{1,1,1},{0,1,1}},
                    {{1,0,0},{0,0,0},{0,1,0},{1,1,0}}};
                SmallFace f; f.color=cell.color; f.sway=cell.sway;
                float contact=0.74f+0.26f*std::clamp(lo[1]/12.0f,0.0f,1.0f);
                f.shade=shades[dirIdx]*contact;
                for(int k=0;k<4;k++)for(int a=0;a<3;a++)
                    f.c[k][a]=unit[dirIdx][k][a]>0.5f?hi[a]:lo[a];
                faces.push_back(f);
            }
        }
    }
    return faces;
}
static void buildSmallTemplates(){
    if(gSmallTemplatesBuilt)return;
    for(int v=0;v<SP_VARIANT_COUNT;v++){
        gSmallTemplateNear[v]=buildSmallTemplate((uint8_t)v,SMALL_PROP_DIV);
        gSmallTemplateFar[v]=buildSmallTemplate((uint8_t)v,SMALL_PROP_LOD_DIV);
    }
    gSmallTemplatesBuilt=true;
}
struct SmallChunkMeshes{
    std::vector<Mesh> nearMeshes,farMeshes;
    int nearInstances=0,farInstances=0;
    long nearVertices=0,farVertices=0,nearQuads=0,farQuads=0;
};
static Mesh uploadSmallMesh(std::vector<float>&verts,std::vector<float>&norms,
                            std::vector<float>&uvs,std::vector<unsigned char>&cols,
                            std::vector<unsigned short>&idxs){
    Mesh m={0};
    if(verts.empty())return m;
    m.vertexCount=(int)(verts.size()/3); m.triangleCount=(int)(idxs.size()/3);
    m.vertices=(float*)MemAlloc(verts.size()*sizeof(float));memcpy(m.vertices,verts.data(),verts.size()*sizeof(float));
    m.normals=(float*)MemAlloc(norms.size()*sizeof(float));memcpy(m.normals,norms.data(),norms.size()*sizeof(float));
    m.texcoords=(float*)MemAlloc(uvs.size()*sizeof(float));memcpy(m.texcoords,uvs.data(),uvs.size()*sizeof(float));
    m.colors=(unsigned char*)MemAlloc(cols.size());memcpy(m.colors,cols.data(),cols.size());
    m.indices=(unsigned short*)MemAlloc(idxs.size()*sizeof(unsigned short));memcpy(m.indices,idxs.data(),idxs.size()*sizeof(unsigned short));
    UploadMesh(&m,false); return m;
}
static void buildSmallChunkMeshes(int cx,int cz,SmallChunkMeshes&out){
    buildSmallTemplates();
    float x0=cx*CHUNK_SIZE*CUBE_SIZE,x1=x0+CHUNK_SIZE*CUBE_SIZE;
    float z0=cz*CHUNK_SIZE*CUBE_SIZE,z1=z0+CHUNK_SIZE*CUBE_SIZE;
    for(int lod=0;lod<2;lod++){
        std::vector<float>verts,norms,uvs;std::vector<unsigned char>cols;std::vector<unsigned short>idxs;
        auto flush=[&](){
            if(verts.empty())return;
            Mesh m=uploadSmallMesh(verts,norms,uvs,cols,idxs);
            (lod==0?out.nearMeshes:out.farMeshes).push_back(m);
            verts.clear();norms.clear();uvs.clear();cols.clear();idxs.clear();
        };
        for(const SmallPropInstance&inst:gSmallProps){
            if(inst.base.x<x0||inst.base.x>=x1||inst.base.z<z0||inst.base.z>=z1)continue;
            if(lod==0)out.nearInstances++;else out.farInstances++;
            const std::vector<SmallFace>&tpl=(lod==0)?gSmallTemplateNear[inst.variant]:gSmallTemplateFar[inst.variant];
            float unit=CUBE_SIZE*inst.scale/(float)SMALL_PROP_DIV;
            for(const SmallFace&f:tpl){
                if((int)(verts.size()/12)>=14000)flush(); // split indici 16-bit
                unsigned short baseIdx=(unsigned short)(verts.size()/3);
                const int order[6]={0,1,2,0,2,3};
                for(int k=0;k<6;k++)idxs.push_back(baseIdx+(unsigned short)order[k]);
                float noise=0.95f+0.10f*hash3D((int)(f.c[0][0]*2),(int)(f.c[0][1]*2),(int)(f.c[0][2]*2),gWorldSeed+inst.variant*131u);
                for(int k=0;k<4;k++){
                    float lx=f.c[k][0],ly=f.c[k][1],lz=f.c[k][2],rx=lx,rz=lz;
                    if(inst.rot==1){rx=lz;rz=-lx;}else if(inst.rot==2){rx=-lx;rz=-lz;}else if(inst.rot==3){rx=-lz;rz=lx;}
                    verts.push_back(inst.base.x+rx*unit);
                    verts.push_back(inst.base.y+ly*unit);
                    verts.push_back(inst.base.z+rz*unit);
                    norms.push_back(inst.base.x);norms.push_back(inst.base.y);norms.push_back(inst.base.z);
                    uvs.push_back(inst.phase);
                    uvs.push_back(std::clamp(ly/24.0f,0.0f,1.0f)*f.sway);
                    cols.push_back((unsigned char)std::clamp(f.color.r*f.shade*noise,0.0f,255.0f));
                    cols.push_back((unsigned char)std::clamp(f.color.g*f.shade*noise,0.0f,255.0f));
                    cols.push_back((unsigned char)std::clamp(f.color.b*f.shade*noise,0.0f,255.0f));
                    cols.push_back(255);
                }
                if(lod==0){out.nearVertices+=4;out.nearQuads++;}
                else{out.farVertices+=4;out.farQuads++;}
            }
        }
        flush();
    }
}

// ----------------------------------------------------------------------------
// Entry point
// ----------------------------------------------------------------------------

// ----------------------------------------------------------------------------
// GAMEPLAY DEMO PIANO TOTALE (locale): party, combattimento, boss, gear,
// ordini raccolta, villaggio vivo/servizi, UI snella controller Xbox.
// ----------------------------------------------------------------------------
struct HeroDef { const char* name; const char* element; Color main; Color accent; float hp, atk, def, spd, mag; };
static const HeroDef HERO_DEFS[4] = {
    {"Kael",  "Cristallo", {52,92,150,255},  {96,220,255,255}, 120, 16, 10, 1.00f, 12},
    {"Sylva", "Foresta",   {54,128,66,255},  {255,214,92,255}, 105, 14, 8,  1.12f, 15},
    {"Bruno", "Montagna",  {138,78,48,255},  {255,150,64,255}, 150, 19, 14, 0.88f, 6},
    {"Nyx",   "Void",      {62,42,104,255},  {210,120,255,255},100, 15, 7,  1.08f, 19},
};
struct HeroState { float hp=100; int level=1; int xp=0; };
struct GearSetDef {
    const char* name; const char* material; const char* rarity; const char* type;
    Color primary, secondary, accent; int price; float dmg, def, spd, crit, mag, weight;
    const char* bonus2; const char* bonus4; const char* bonus7;
};
// 30 set ispirati alla reference Minecraft Dungeons: armi/armature/artefatti/
// archi colorati e dettagliati. Ogni set = 7 pezzi = 210 prop uniche.
static const GearSetDef GEAR_SETS[30] = {
 {"Recluta di Legno","Legno","Comune","Spada+Scudo",{138,90,48,255},{106,69,38,255},{200,168,106,255},180,9,12,.5f,3,1,8,"+5% raccolta","+8 difesa","Colpo sicuro"},
 {"Guardia di Ferro","Ferro","Comune","Spada+Scudo",{150,156,166,255},{92,98,112,255},{220,224,232,255},320,13,18,.2f,4,2,14,"+10 HP","+12 difesa","Muro di ferro"},
 {"Cacciatore Verde","Cuoio","Comune","Arco",{74,124,58,255},{48,82,42,255},{214,190,110,255},340,14,10,1.2f,9,3,7,"+funghi/foglie","+10% velocita'","Freccia tripla"},
 {"Acolito Ciano","Cristallo","Non comune","Bastone+Artefatto",{54,150,190,255},{32,92,140,255},{150,240,255,255},620,16,11,.6f,6,18,8,"+12 magia","Scudo cristallo","Nova ciano"},
 {"Pelle di Lupo","Pelliccia","Non comune","Asce",{122,104,86,255},{82,66,52,255},{236,226,204,255},680,19,13,1.0f,10,2,10,"+carne","+15% critico","Furia lupo"},
 {"Rame del Fiume","Rame","Non comune","Tridente",{176,104,64,255},{52,140,150,255},{170,240,230,255},720,18,14,.7f,7,10,11,"+pesce/materiali","Onda lenta","Marea"},
 {"Strega Viola","Ossidiana","Raro","Falce+Artefatto",{86,52,140,255},{42,28,82,255},{226,150,255,255},1250,24,14,.8f,12,24,9,"+essenze","Drain vita","Eclissi"},
 {"Cavaliere Ambra","Ambra","Raro","Lancia+Scudo",{196,132,44,255},{128,78,30,255},{255,220,130,255},1320,25,22,.5f,8,8,15,"+minerali","+18 difesa","Carica ambra"},
 {"Sentinella Neve","Ghiaccio","Raro","Arco lungo",{190,226,244,255},{110,160,205,255},{255,255,255,255},1400,26,15,.9f,13,16,10,"nemici lenti","Freccia gelo","Tempesta neve"},
 {"Fabbro Vulcano","Basaltio","Raro","Martello",{70,58,58,255},{150,58,34,255},{255,150,64,255},1500,30,20,.1f,7,12,19,"+minerali","Ustione","Eruzione"},
 {"Pirata del Void","Void","Epico","Sciabole",{52,38,92,255},{24,18,52,255},{196,120,255,255},2300,34,17,1.4f,18,18,9,"+essenze void","Blink","Tempesta void"},
 {"Regina Fungo","Micelio","Epico","Bastone+Artefatto",{166,72,92,255},{96,132,70,255},{255,214,150,255},2400,30,18,.7f,10,30,10,"+funghi x2","Spore curative","Foresta viva"},
 {"Drago Smeraldo","Smeraldo","Epico","Spada drago",{36,150,92,255},{20,92,60,255},{190,255,190,255},2600,38,24,.8f,14,20,13,"+foglie","Soffio verde","Drago smeraldo"},
 {"Golem Dorato","Oro","Epico","Martello+Scudo",{214,164,52,255},{146,104,34,255},{255,240,170,255},2800,36,32,.0f,6,10,24,"+oro vendite","Pelle oro","Colosso"},
 {"Arciere Stella","Argento stellare","Epico","Arco stellare",{150,170,230,255},{70,86,160,255},{255,244,190,255},2900,40,18,1.1f,20,22,9,"critici luminosi","Pioggia stelle","Supernova"},
 {"Angelo Caduto","Piume rosse","Leggendario","Spadone runico",{236,228,220,255},{150,52,58,255},{255,190,120,255},4200,48,28,.7f,16,28,15,"ali: +velocita'","Giudizio","Caduta celeste"},
 {"Guardiano Antico","Pietra runica","Leggendario","Martello colossale",{128,132,140,255},{74,78,92,255},{255,190,80,255},4500,50,40,-.1f,8,14,28,"+minerali rari","Terremoto","Sentinella eterna"},
 {"Drago Cristallo","Cristallo vivo","Leggendario","Lame cristallo",{96,210,240,255},{120,90,220,255},{230,250,255,255},4800,52,26,1.0f,18,34,12,"+cristalli","Ali cristallo","Respiro drago"},
 {"Signore Tempo","Sabbia eterna","Leggendario","Clessidra+Falce",{216,178,96,255},{120,92,54,255},{255,244,190,255},5000,46,25,.9f,15,36,11,"ordini +10%","Rallenta boss","Loop temporale"},
 {"Necromante","Osso","Leggendario","Bastone osseo",{220,214,196,255},{62,58,72,255},{150,255,190,255},4600,44,22,.6f,12,40,10,"loot extra","Spiriti","Armata ossa"},
 {"Fenice","Piuma fenice","Mitico","Arco fenice",{240,116,44,255},{170,44,40,255},{255,220,110,255},7200,62,30,1.2f,22,38,11,"revive 1 volta","Fiamme vive","Rinascita"},
 {"Abisso","Abisso","Mitico","Tridente abisso",{28,62,110,255},{12,28,62,255},{110,240,255,255},7600,64,32,.8f,18,42,14,"+essenze","Pressione","Maremoto"},
 {"Serafino","Luce ancestrale","Mitico","Lancia serafino",{248,240,214,255},{210,170,80,255},{255,255,255,255},8200,68,36,1.0f,20,44,13,"cura party","Anelli occhi","Giudizio ancestrale"},
 {"Evangelion Void","Nucleo rosso","Mitico","Lancia lunga",{92,60,150,255},{38,28,78,255},{255,70,70,255},8800,72,34,1.1f,24,46,14,"campo AT","Ali luce","Impatto finale"},
 {"Recluta Arcobaleno","Prisma","Raro","Arco prisma",{220,90,140,255},{70,170,220,255},{255,230,120,255},1600,28,16,1.0f,14,20,9,"colori: +loot","Frecce prisma","Arcobaleno"},
 {"Minatore Profondo","Ferro nero","Non comune","Piccone",{84,78,74,255},{48,44,42,255},{255,190,90,255},760,20,16,.4f,6,4,16,"+minerali x2","Scavo rapido","Vena madre"},
 {"Bardo Errante","Legno sonoro","Raro","Liuto+Artefatto",{170,120,70,255},{96,64,44,255},{255,214,150,255},1450,24,15,1.1f,11,26,8,"prezzi migliori","Canzone party","Concerto"},
 {"Assassino Ombra","Ombra","Epico","Pugnali",{44,44,58,255},{20,20,30,255},{170,120,255,255},2700,42,16,1.6f,26,14,7,"dalle spalle x2","Invisibilita'","Mille tagli"},
 {"Paladino Sole","Sole","Leggendario","Mazza+Scudo",{244,196,76,255},{180,120,40,255},{255,250,210,255},4700,50,34,.5f,12,30,17,"cura a colpi","Scudo sole","Alba eterna"},
 {"Custode Reliquie","Reliquia","Mitico","Artefatti",{150,110,190,255},{84,58,130,255},{255,220,150,255},8000,58,34,.9f,18,50,12,"reliquie x2","Museo vivo","Collezione completa"},
};
static const char* GEAR_PIECES[7] = {"Arma","Scudo","Elmo","Corazza","Spallacci","Stivali","Talismano"};
static const char* MATERIAL_NAMES[6] = {"Funghi","Carne","Foglie","Minerali","Cristalli","Essenze/Sabbia"};
static const char* ORDER_NAMES[6] = {"funghi","carne","foglie","minerali","cristalli","essenze"};
struct Enemy { Vector3 pos; float hp,maxHp,speed,dmg,cooldown,phase; int type; bool alive=true, elite=false;
    float flash=0, kbx=0, kbz=0; // Night15: hit-flash + knockback
    std::vector<Vector2> path; size_t pathIdx=0; float pathTimer=0, shotCd=1.0f; };
struct Projectile { Vector3 pos, vel; float dmg=5, life=2.0f; Color color=WHITE; bool alive=true; };
// 25 boss unici: 5 categorie dungeon x 5 Piani Maestri.
// archetype: 0 angelo caduto, 1 guardiano, 2 drago, 3 ofanim (ruote/occhi),
// 4 serafino (sei ali), 5 ancestrale tipo Evangelion (maschera/nucleo/braccia lunghe)
// pattern: 0 AoE, 1 radiale, 2 carica, 3 evocazione scheletri, 4 raggi, 5 rallenta tempo
struct BossDef { const char* name; const char* title; int archetype, pattern, weakness;
    Color main, accent, glow; float scale, hpMul, dmgMul, speedMul; };
static const BossDef BOSS_DEFS[25] = {
 // Sotterraneo / Cristallo
 {"CHERUBINO DI VETRO","Guardiano della prima vena",0,0,0,{232,244,248,255},{92,205,235,255},{170,250,255,255},0.92f,0.90f,0.90f,1.00f},
 {"OFANIM DI CRISTALLO","Ruote piene di occhi",3,4,1,{214,240,250,255},{70,160,220,255},{255,240,170,255},1.00f,1.05f,1.00f,0.92f},
 {"SERAFINO DELLA MINIERA","Sei ali nella roccia viva",4,1,2,{240,238,226,255},{210,170,80,255},{150,240,255,255},1.08f,1.20f,1.08f,0.95f},
 {"ANGELO PRISMA","Giudizio rifratto",0,4,3,{248,240,255,255},{220,90,180,255},{120,240,255,255},1.14f,1.38f,1.16f,1.02f},
 {"METATRON CRISTALLO","La voce sotto la montagna",5,1,0,{236,248,255,255},{255,70,70,255},{170,250,255,255},1.28f,1.65f,1.30f,0.90f},
 // Forestale
 {"CHERUBINO DI MUSCHIO","Custode delle radici",0,3,1,{226,238,205,255},{86,150,66,255},{190,255,150,255},0.92f,0.92f,0.88f,1.05f},
 {"OFANIM DEL BOSCO","Occhi tra le foglie",3,3,2,{220,236,205,255},{62,120,52,255},{255,220,120,255},1.00f,1.08f,0.98f,0.95f},
 {"SERAFINO VERDE","Sei ali di foglie e luce",4,1,3,{238,248,220,255},{70,170,90,255},{255,240,170,255},1.08f,1.22f,1.06f,1.00f},
 {"ANGELO DELLE RADICI","Il bosco si alza in piedi",5,2,0,{232,240,214,255},{110,72,42,255},{150,255,150,255},1.16f,1.40f,1.18f,1.00f},
 {"GABRIELE DELLA FORESTA","Annuncio tra gli alberi giganti",4,4,1,{248,252,232,255},{255,190,80,255},{190,255,190,255},1.28f,1.68f,1.28f,0.96f},
 // Montano
 {"GUARDIANO DI PIETRA","Sentinella della prima cresta",1,2,2,{150,152,160,255},{255,150,64,255},{255,210,140,255},0.96f,1.02f,0.98f,0.88f},
 {"OFANIM DI ROCCIA","Ruote di granito e fuoco",3,0,3,{196,188,180,255},{196,92,44,255},{255,170,80,255},1.04f,1.14f,1.05f,0.88f},
 {"SERAFINO VULCANO","Ali di cenere e lava",4,1,0,{238,220,205,255},{220,80,40,255},{255,190,90,255},1.12f,1.30f,1.14f,0.94f},
 {"COLOSSO ANCESTRALE","La montagna con una maschera",5,2,1,{170,164,158,255},{255,70,50,255},{255,170,80,255},1.22f,1.48f,1.24f,0.86f},
 {"MICHELE DELLA VETTA","Spada sopra le nuvole",0,4,2,{248,242,230,255},{255,190,80,255},{255,240,190,255},1.32f,1.75f,1.34f,0.98f},
 // Castello Void
 {"ANGELO CADUTO","Esule del castello vuoto",0,0,3,{238,230,220,255},{190,52,62,255},{255,190,120,255},1.00f,1.00f,1.00f,1.00f},
 {"OFANIM DEL VOID","Ruote nel nulla, occhi ovunque",3,4,0,{226,214,250,255},{140,84,220,255},{255,120,200,255},1.08f,1.16f,1.08f,0.94f},
 {"SERAFINO D'OMBRA","Sei ali nere, luce viola",4,1,1,{92,72,140,255},{210,120,255,255},{255,150,255,255},1.16f,1.34f,1.16f,1.02f},
 {"ANGELO EVANGELION","Maschera, nucleo, ali di luce",5,2,2,{150,120,220,255},{255,60,60,255},{255,180,120,255},1.26f,1.55f,1.26f,1.04f},
 {"LUCIFERO ANCESTRALE","Il primo nome nel void",5,1,3,{248,238,230,255},{255,50,60,255},{210,140,255,255},1.40f,1.90f,1.42f,1.00f},
 // Tempo
 {"CUSTODE DELLA SABBIA","Clessidra con le ali",0,5,0,{240,226,196,255},{214,170,84,255},{110,230,220,255},0.96f,0.98f,0.94f,1.02f},
 {"OFANIM DELL'OROLOGIO","Ingranaggi pieni di occhi",3,5,1,{238,228,200,255},{170,130,60,255},{255,244,190,255},1.05f,1.14f,1.02f,0.94f},
 {"SERAFINO DELLE ORE","Sei ali, dodici rintocchi",4,1,2,{248,240,214,255},{210,170,80,255},{160,240,230,255},1.14f,1.32f,1.12f,0.98f},
 {"ANGELO DEL LOOP","Muore e ritorna uguale",5,5,3,{232,220,205,255},{255,80,70,255},{140,240,230,255},1.24f,1.52f,1.22f,1.04f},
 {"CRONOS ANCESTRALE","Padre di tutti i dungeon",5,1,0,{252,244,220,255},{255,60,60,255},{255,230,150,255},1.42f,1.95f,1.45f,0.96f},
};
static const char* BOSS_PATTERN_NAMES[6]={"attacco ad area","onde radiali","carica ancestrale","evoca scheletri","raggi di luce","rallenta il tempo"};
struct BossState { bool active=false, alive=false; Vector3 pos; float hp=1,maxHp=1,cooldown=0,telegraph=0,phase=0;
    int type=0, defIdx=0, pattern=0, weakness=0; const char* name=""; const char* title="";
    float scale=1.0f, dmgMul=1.0f, speedMul=1.0f, chargeTimer=0; int lastPhase=-1; float auraTimer=0; Vector3 chargeDir={0,0,0}; };
struct GameState {
    HeroState heroes[4]; int active=0;
    int dungeonLevel[5]={1,1,1,1,1}; int currentKind=0; bool master=false; int masterTier=0;
    int villageLevel=1; float villageProgress=0.25f; int buildStage=1; float buildTimer=0; float villageClock=0;
    int gold=250; int materials[6]={6,4,8,5,2,1};
    int runGold=0; int runMaterials[6]={}; std::vector<std::pair<int,int>> runGear;
    bool owned[30][7]={}; int equippedSet=0; int weaponUpgrade=0; int enchant=0; int potions=2;
    int orders[4]={4,0,3,5}; int menu=0; int menuSel=0; // 1 inventario 2 villaggio
    float attackTimer=0, abilityCd=0, rollTimer=0, rollCd=0, hurtFlash=0, invuln=0, messageTimer=0, time=0, slowTimer=0;
    float tempoTimer=9.0f; int tempoPhase=0; float eventTimer=38.0f; float menuRepeat=0; float auraTimer=0; int combo=0; float comboTimer=0; int missionsClaimed=0; // dungeon Tempo + aura gear
    char message[160]=""; std::vector<Enemy> enemies; std::vector<Projectile> projectiles; BossState boss;
    bool objectiveDone=false, playerDead=false, completedRun=false; int kills=0;
    float volume=0.70f, musicVolume=0.32f, particleScale=1.0f, shakeScale=1.0f; bool muted=false;
    uint32_t rng=12345;
};
static GameState gGame;
static uint32_t gameRand(){ gGame.rng=gGame.rng*1664525u+1013904223u; return gGame.rng>>8; }
static float gameRandf(){ return (gameRand()%10000)/10000.0f; }
static void gameMessage(const char* fmt,...){ va_list ap; va_start(ap,fmt); vsnprintf(gGame.message,sizeof(gGame.message),fmt,ap); va_end(ap); gGame.messageTimer=4.0f; }
static int ownedPieces(int set){ int n=0; for(int i=0;i<7;i++) if(gGame.owned[set][i]) n++; return n; }
static void gearTotals(float& dmg,float& def,float& spd,float& crit,float& mag){
    const GearSetDef& g=GEAR_SETS[gGame.equippedSet]; int n=ownedPieces(gGame.equippedSet);
    float f=n/7.0f; dmg=g.dmg*f+gGame.weaponUpgrade*3.0f; def=g.def*f; spd=g.spd*f; crit=g.crit*f; mag=g.mag*f+gGame.enchant*4.0f;
    if(n>=2){ dmg*=1.08f; mag*=1.08f; } if(n>=4){ def*=1.15f; spd+=0.08f; } if(n>=7){ dmg*=1.18f; crit+=6; }
}
static float heroAtk(int i){ float d,df,s,c,m; gearTotals(d,df,s,c,m); return HERO_DEFS[i].atk+d+(gGame.heroes[i].level-1)*2.0f; }
static float heroDef(int i){ float d,df,s,c,m; gearTotals(d,df,s,c,m); return HERO_DEFS[i].def+df; }
static void initGame(uint32_t seed){
    gGame=GameState{}; gGame.rng=seed^0x51ab3u;
    for(int i=0;i<4;i++){ gGame.heroes[i].hp=HERO_DEFS[i].hp; }
    for(int i=0;i<7;i++) gGame.owned[0][i]=true;
    gGame.owned[1][0]=gGame.owned[1][2]=true; gGame.owned[2][0]=true;
    gameMessage("Villaggio vivo: scegli dungeon, ordini ai compagni, torna con loot");
}
// --- Salvataggio v2: header, checksum, scrittura atomica tmp+rename, backup .bak ---
static uint32_t saveChecksum(const std::string& body){
    uint32_t h=2166136261u; for(unsigned char c:body){h^=c;h*=16777619u;} return h;
}
static std::string serializeGame(const GameState& g){
    char buf[512]; std::string out;
    auto line=[&](const char* fmt,...){ va_list ap; va_start(ap,fmt);
        vsnprintf(buf,sizeof(buf),fmt,ap); va_end(ap); out+=buf; out+='\n'; };
    line("gold %d",g.gold);
    line("village %d %d %.4f",g.villageLevel,g.buildStage,g.villageProgress);
    line("gear %d %d %d %d",g.equippedSet,g.weaponUpgrade,g.enchant,g.potions);
    line("dungeon %d %d %d %d %d",g.dungeonLevel[0],g.dungeonLevel[1],g.dungeonLevel[2],g.dungeonLevel[3],g.dungeonLevel[4]);
    line("materials %d %d %d %d %d %d",g.materials[0],g.materials[1],g.materials[2],g.materials[3],g.materials[4],g.materials[5]);
    line("party %d %d %d %d %d %d",g.active,g.orders[0],g.orders[1],g.orders[2],g.orders[3],g.missionsClaimed);
    line("settings %.3f %.3f %.3f %.3f %d",g.volume,g.musicVolume,g.particleScale,g.shakeScale,g.muted?1:0);
    for(int i=0;i<4;i++) line("hero %d %d %d %.1f",i,g.heroes[i].level,g.heroes[i].xp,g.heroes[i].hp);
    for(int set=0;set<30;set++){ std::string bits; for(int i=0;i<7;i++)bits+=g.owned[set][i]?'1':'0';
        line("set %d %s",set,bits.c_str()); }
    return out;
}
static bool deserializeGameV2(const std::string& text,GameState& g){
    const char* hdr="VOXELDUNGEON_SAVE_V2\n";
    if(text.rfind(hdr,0)!=0) return false;
    size_t nl=text.find('\n',strlen(hdr)); if(nl==std::string::npos)return false;
    unsigned want=0; if(sscanf(text.c_str()+strlen(hdr),"checksum %u",&want)!=1)return false;
    std::string body=text.substr(nl+1);
    if(saveChecksum(body)!=(uint32_t)want) return false;
    GameState t=g; // applica solo se tutto il payload e' coerente
    const char* cur=body.c_str();
    char key[32]; int consumed=0;
    while(*cur){
        if(sscanf(cur,"%31s%n",key,&consumed)!=1) break;
        const char* rest=cur+consumed;
        if(!strcmp(key,"gold")){ if(sscanf(rest,"%d",&t.gold)!=1)return false; }
        else if(!strcmp(key,"village")){ if(sscanf(rest,"%d %d %f",&t.villageLevel,&t.buildStage,&t.villageProgress)!=3)return false; }
        else if(!strcmp(key,"gear")){ if(sscanf(rest,"%d %d %d %d",&t.equippedSet,&t.weaponUpgrade,&t.enchant,&t.potions)!=4)return false; }
        else if(!strcmp(key,"dungeon")){ if(sscanf(rest,"%d %d %d %d %d",&t.dungeonLevel[0],&t.dungeonLevel[1],&t.dungeonLevel[2],&t.dungeonLevel[3],&t.dungeonLevel[4])!=5)return false; }
        else if(!strcmp(key,"materials")){ if(sscanf(rest,"%d %d %d %d %d %d",&t.materials[0],&t.materials[1],&t.materials[2],&t.materials[3],&t.materials[4],&t.materials[5])!=6)return false; }
        else if(!strcmp(key,"party")){ if(sscanf(rest,"%d %d %d %d %d %d",&t.active,&t.orders[0],&t.orders[1],&t.orders[2],&t.orders[3],&t.missionsClaimed)!=6)return false; }
        else if(!strcmp(key,"settings")){ int m=0; if(sscanf(rest,"%f %f %f %f %d",&t.volume,&t.musicVolume,&t.particleScale,&t.shakeScale,&m)!=5)return false; t.muted=m!=0; }
        else if(!strcmp(key,"hero")){ int i,lv,xp; float hp;
            if(sscanf(rest,"%d %d %d %f",&i,&lv,&xp,&hp)!=4||i<0||i>3)return false;
            t.heroes[i].level=lv;t.heroes[i].xp=xp;t.heroes[i].hp=hp; }
        else if(!strcmp(key,"set")){ int set; char bits[16];
            if(sscanf(rest,"%d %15s",&set,bits)!=2||set<0||set>29||strlen(bits)!=7)return false;
            for(int i=0;i<7;i++)t.owned[set][i]=bits[i]=='1'; }
        else return false;
        const char* eol=strchr(cur,'\n'); if(!eol)break; cur=eol+1;
    }
    t.gold=std::clamp(t.gold,0,9999999); t.villageLevel=std::clamp(t.villageLevel,1,30);
    t.buildStage=std::clamp(t.buildStage,0,24); t.villageProgress=std::clamp(t.villageProgress,0.0f,1.0f);
    t.equippedSet=std::clamp(t.equippedSet,0,29); t.weaponUpgrade=std::clamp(t.weaponUpgrade,0,20);
    t.enchant=std::clamp(t.enchant,0,20); t.potions=std::clamp(t.potions,0,99);
    t.active=std::clamp(t.active,0,3); t.missionsClaimed=std::clamp(t.missionsClaimed,0,99);
    for(int i=0;i<5;i++)t.dungeonLevel[i]=std::clamp(t.dungeonLevel[i],1,999);
    for(int i=0;i<6;i++)t.materials[i]=std::clamp(t.materials[i],0,99999);
    for(int i=0;i<4;i++){t.orders[i]=std::clamp(t.orders[i],0,5);
        t.heroes[i].level=std::clamp(t.heroes[i].level,1,999);
        t.heroes[i].xp=std::clamp(t.heroes[i].xp,0,999999);
        t.heroes[i].hp=std::clamp(t.heroes[i].hp,1.0f,HERO_DEFS[i].hp+(t.heroes[i].level-1)*12.0f);}
    t.volume=std::clamp(t.volume,0.0f,1.0f); t.musicVolume=std::clamp(t.musicVolume,0.0f,1.0f);
    t.particleScale=std::clamp(t.particleScale,0.25f,1.5f); t.shakeScale=std::clamp(t.shakeScale,0.0f,1.5f);
    g=t; return true;
}
static bool readWholeFile(const char* path,std::string& out){
    FILE* f=fopen(path,"rb"); if(!f)return false;
    char buf[4096]; size_t n; out.clear();
    while((n=fread(buf,1,sizeof(buf),f))>0)out.append(buf,n);
    fclose(f); return true;
}
static bool writeWholeFile(const char* path,const std::string& data){
    FILE* f=fopen(path,"wb"); if(!f)return false;
    bool ok=fwrite(data.data(),1,data.size(),f)==data.size();
    if(fclose(f)!=0)ok=false; return ok;
}
static void saveGame(bool autotest){
    if(autotest) return;
    std::string body=serializeGame(gGame);
    char hdr[96]; snprintf(hdr,sizeof(hdr),"VOXELDUNGEON_SAVE_V2\nchecksum %u\n",saveChecksum(body));
    std::string data=std::string(hdr)+body;
    std::string previous;
    if(readWholeFile("voxeldungeon_save.txt",previous)&&!previous.empty())
        writeWholeFile("voxeldungeon_save.bak",previous); // ultimo salvataggio buono
    if(!writeWholeFile("voxeldungeon_save.tmp",data))return;
    remove("voxeldungeon_save.txt");
    if(rename("voxeldungeon_save.tmp","voxeldungeon_save.txt")!=0)
        writeWholeFile("voxeldungeon_save.txt",data); // fallback filesystem ostile
}
static bool loadLegacySave(const std::string& text){
    const char* cur=text.c_str(); int a,b,c,d,e,g,h,i,j,k,l,used=0;
    if(sscanf(cur,"%d %d %d %d %d %d %d %d %d %d %d%n",&a,&b,&c,&d,&e,&g,&h,&i,&j,&k,&l,&used)!=11)return false;
    cur+=used;
    gGame.gold=a;gGame.villageLevel=b;gGame.buildStage=c;gGame.equippedSet=std::clamp(d,0,29);
    gGame.weaponUpgrade=e;gGame.enchant=g;gGame.potions=h;
    gGame.dungeonLevel[0]=i;gGame.dungeonLevel[1]=j;gGame.dungeonLevel[2]=k;gGame.dungeonLevel[3]=l;
    int t; if(sscanf(cur,"%d%n",&t,&used)==1){gGame.dungeonLevel[4]=t;cur+=used;}
    for(int m=0;m<6;m++) if(sscanf(cur,"%d%n",&gGame.materials[m],&used)==1)cur+=used;
    for(int m=0;m<4;m++){int lv,xp;float hp;
        if(sscanf(cur,"%d %d %f%n",&lv,&xp,&hp,&used)==3){gGame.heroes[m].level=lv;gGame.heroes[m].xp=xp;gGame.heroes[m].hp=hp;cur+=used;}}
    char line[32]; for(int set=0;set<30;set++)
        if(sscanf(cur,"%31s%n",line,&used)==1){cur+=used;
            for(int pp=0;pp<7&&line[pp];pp++)gGame.owned[set][pp]=line[pp]=='1';}
    return true;
}
static void loadGame(bool autotest){
    if(autotest) return;
    std::string text;
    if(readWholeFile("voxeldungeon_save.txt",text)){
        if(deserializeGameV2(text,gGame))return;
        if(loadLegacySave(text))return;
    }
    // Main corrotto/assente: recupera dal backup prima di arrendersi.
    if(readWholeFile("voxeldungeon_save.bak",text)&&deserializeGameV2(text,gGame))
        gameMessage("Salvataggio recuperato dal backup");
}
static bool saveSelfTest(){
    GameState probe=gGame; probe.gold=424242; probe.dungeonLevel[4]=17; probe.orders[2]=5;
    probe.owned[23][6]=true; probe.volume=0.42f;
    std::string body=serializeGame(probe);
    char hdr[96]; snprintf(hdr,sizeof(hdr),"VOXELDUNGEON_SAVE_V2\nchecksum %u\n",saveChecksum(body));
    GameState back{}; bool ok=deserializeGameV2(std::string(hdr)+body,back);
    ok=ok&&back.gold==424242&&back.dungeonLevel[4]==17&&back.orders[2]==5&&back.owned[23][6];
    std::string corrupt=std::string(hdr)+body; corrupt[corrupt.size()-3]='9';
    GameState untouched{}; untouched.gold=777;
    ok=ok&&!deserializeGameV2(corrupt,untouched)&&untouched.gold==777;
    printf("SAVE_SELFTEST ok=%d checksum=%u bytes=%d\n",ok?1:0,saveChecksum(body),(int)body.size());
    fflush(stdout); return ok;
}
// --- Audio placeholder procedurale: niente asset esterni, synth raylib ---
enum SfxKind{ SFX_SWING=0,SFX_HIT,SFX_LOOT,SFX_UI,SFX_BOSS,SFX_POTION,SFX_HURT,SFX_LEVELUP,SFX_COUNT };
struct AudioEngine{ bool ready=false; Sound sfx[SFX_COUNT]{}; Sound ambient{}; float lastPlay[SFX_COUNT]={}; };
static AudioEngine gAudio;
static Wave synthWave(float seconds,float f0,float f1,float noiseAmt,float decay,int waveKind){
    const int rate=22050; int frames=(int)(seconds*rate);
    short* data=(short*)malloc(sizeof(short)*frames);
    uint32_t rng=0x1234567u; float phase=0;
    for(int i=0;i<frames;i++){ float t=(float)i/frames;
        float freq=f0+(f1-f0)*t; phase+=6.2831853f*freq/rate;
        rng=rng*1664525u+1013904223u; float noise=((rng>>9)%2000)/1000.0f-1.0f;
        float tone=waveKind==1?(sinf(phase)>0?0.55f:-0.55f):sinf(phase);
        if(waveKind==2)tone=sinf(phase)*0.7f+sinf(phase*2.0f)*0.3f;
        float env=expf(-decay*t)*(1.0f-t*0.25f);
        float v=(tone*(1.0f-noiseAmt)+noise*noiseAmt)*env;
        data[i]=(short)(std::clamp(v,-1.0f,1.0f)*26000.0f); }
    Wave w{}; w.frameCount=frames; w.sampleRate=rate; w.sampleSize=16; w.channels=1; w.data=data; return w;
}
static Wave synthAmbientWave(){
    const int rate=22050,seconds=8,frames=rate*seconds;
    short* data=(short*)malloc(sizeof(short)*frames);
    const float notes[4]={110.0f,164.81f,220.0f,261.63f}; // La minore, pad fantasy
    for(int i=0;i<frames;i++){ float t=(float)i/rate; float v=0;
        for(int n=0;n<4;n++){ float swell=0.55f+0.45f*sinf(6.2831853f*(t/seconds)+n*1.7f);
            v+=sinf(6.2831853f*notes[n]*t)*0.16f*swell; }
        v+=sinf(6.2831853f*440.0f*t)*0.035f*(0.5f+0.5f*sinf(6.2831853f*t/seconds*2.0f));
        float fade=std::min(1.0f,std::min(t,seconds-t)/0.8f);
        data[i]=(short)(std::clamp(v*fade,-1.0f,1.0f)*22000.0f); }
    Wave w{}; w.frameCount=frames; w.sampleRate=rate; w.sampleSize=16; w.channels=1; w.data=data; return w;
}
static uint32_t waveChecksum(const Wave& w){
    uint32_t h=2166136261u; const unsigned char* b=(const unsigned char*)w.data;
    size_t bytes=(size_t)w.frameCount*2;
    for(size_t i=0;i<bytes;i+=97){h^=b[i];h*=16777619u;} return h;
}
static void initAudioGame(bool autotest){
    Wave waves[SFX_COUNT]={
        synthWave(0.16f,720,240,0.55f,4.0f,0),   // swing: whoosh
        synthWave(0.14f,190,70,0.35f,7.0f,1),    // hit: thud
        synthWave(0.34f,880,1560,0.02f,3.0f,2),  // loot: arpeggio-ish
        synthWave(0.09f,660,880,0.0f,5.0f,0),    // ui click
        synthWave(0.85f,82,49,0.12f,1.8f,2),     // boss boom ancestrale
        synthWave(0.42f,520,1040,0.05f,2.5f,0),  // pozione
        synthWave(0.22f,300,130,0.25f,5.0f,1),   // danno subito
        synthWave(0.65f,523,1046,0.0f,2.2f,2),   // level up
    };
    Wave ambient=synthAmbientWave();
    uint32_t sum=waveChecksum(ambient);
    for(int i=0;i<SFX_COUNT;i++)sum^=waveChecksum(waves[i])<<(i%13);
    printf("AUDIO_SYNTH sfx=%d ambient_frames=%d checksum=%u autotest=%d\n",
           (int)SFX_COUNT,ambient.frameCount,sum,autotest?1:0); fflush(stdout);
    if(autotest){ for(auto&w:waves)UnloadWave(w); UnloadWave(ambient); return; }
    InitAudioDevice();
    if(!IsAudioDeviceReady()){ for(auto&w:waves)UnloadWave(w); UnloadWave(ambient); return; }
    for(int i=0;i<SFX_COUNT;i++){ gAudio.sfx[i]=LoadSoundFromWave(waves[i]); UnloadWave(waves[i]); }
    gAudio.ambient=LoadSoundFromWave(ambient); UnloadWave(ambient);
    gAudio.ready=true;
    SetSoundVolume(gAudio.ambient,gGame.muted?0.0f:gGame.musicVolume);
    PlaySound(gAudio.ambient);
}
static void playSfx(int kind,float pitch=1.0f){
    if(!gAudio.ready||gGame.muted||kind<0||kind>=SFX_COUNT)return;
    float now=(float)GetTime();
    if(now-gAudio.lastPlay[kind]<0.045f)return; // niente mitraglia sullo stesso suono
    gAudio.lastPlay[kind]=now;
    SetSoundVolume(gAudio.sfx[kind],gGame.volume);
    SetSoundPitch(gAudio.sfx[kind],pitch*(0.96f+gameRandf()*0.08f));
    PlaySound(gAudio.sfx[kind]);
}
static void updateAudioGame(bool inDungeon,bool bossActive){
    if(!gAudio.ready)return;
    SetSoundVolume(gAudio.ambient,gGame.muted?0.0f:gGame.musicVolume*(bossActive?1.25f:1.0f));
    SetSoundPitch(gAudio.ambient,bossActive?0.82f:(inDungeon?0.94f:1.0f));
    if(!IsSoundPlaying(gAudio.ambient)&&!gGame.muted)PlaySound(gAudio.ambient);
}
static void shutdownAudioGame(){
    if(!gAudio.ready)return;
    for(int i=0;i<SFX_COUNT;i++)UnloadSound(gAudio.sfx[i]);
    UnloadSound(gAudio.ambient); CloseAudioDevice(); gAudio.ready=false;
}
static int minHeroLevel(){ int m=999; for(auto&h:gGame.heroes)m=std::min(m,h.level); return m; }
static void resolveOrders(bool insideDungeon){
    int lvl=minHeroLevel();
    for(int i=0;i<4;i++){ if(i==gGame.active) continue;
        bool ok=gameRandf()<0.60f; int mat=gGame.orders[i];
        if(ok){ int qty=(insideDungeon?2+lvl:1+gameRand()%3); gGame.materials[mat]+=qty;
            gameMessage("%s torna con %d %s (liv.%d)",HERO_DEFS[i].name,qty,MATERIAL_NAMES[mat],lvl);
        } else { float ev=gameRandf();
            if(ev<0.25f){ gGame.gold+=35; gameMessage("%s: mercante incontrato, +35 oro",HERO_DEFS[i].name); }
            else if(ev<0.45f){ gGame.materials[4]++; gameMessage("%s: segreto trovato, +1 cristallo",HERO_DEFS[i].name); }
            else gameMessage("%s: raccolta fallita (60%% riuscita)",HERO_DEFS[i].name); }
    }
}
static void villageAdvance(bool completed){
    // Ogni dungeon aggiunge qualcosa di visibile; il livello resta definito dal Piano Maestro.
    gGame.villageProgress+=(completed?0.34f:0.16f);
    while(gGame.villageProgress>=1.0f&&gGame.buildStage<24){gGame.villageProgress-=1.0f;gGame.buildStage++;}
    if(gGame.buildStage>=24)gGame.villageProgress=1.0f;
    gameMessage("Villaggio vivo: cantiere %d/24, qualcosa e' cambiato",gGame.buildStage);
}
// Raggi di collisione coerenti con l'ingombro visivo voxel: niente compenetrazione.
static float enemyRadius(const Enemy& e){
    float r=e.type==4?0.062f:(e.type==3?0.042f:0.046f); // classi scheletro: bruto piu' largo
    return e.elite?r*1.36f:r;
}
static constexpr float PLAYER_RADIUS=0.040f;
static constexpr float BOSS_RADIUS=0.170f;
static bool enemySpawnClear(Vector3 pos,float radius){
    for(const auto&e:gGame.enemies){ if(!e.alive)continue;
        float need=radius+enemyRadius(e)+0.030f;
        if(hypotf(pos.x-e.pos.x,pos.z-e.pos.z)<need)return false; }
    if(gGame.boss.active&&gGame.boss.alive){
        if(hypotf(pos.x-gGame.boss.pos.x,pos.z-gGame.boss.pos.z)<radius+BOSS_RADIUS+0.05f)return false; }
    return true;
}
static void moveActorWalkable(Vector3& pos,float dx,float dz){
    if(dx!=0&&dungeonWalkableWorld(pos.x+dx,pos.z))pos.x+=dx;
    if(dz!=0&&dungeonWalkableWorld(pos.x,pos.z+dz))pos.z+=dz;
}
static bool dungeonCellWalkable(int x,int z){
    return x>1&&x<DUN_X-2&&z>1&&z<DUN_Z-2&&gDunCarved[dunMapIdx(x,z)]&&!gDunBlocked[dunMapIdx(x,z)];
}
static bool dungeonLineOfSight(Vector3 a,Vector3 b){
    float dist=hypotf(b.x-a.x,b.z-a.z); int steps=std::max(1,(int)(dist/(CUBE_SIZE*1.5f)));
    for(int i=1;i<steps;i++){float t=(float)i/steps;
        if(!dungeonWalkableWorld(a.x+(b.x-a.x)*t,a.z+(b.z-a.z)*t))return false;}
    return true;
}
// A* vero sulla griglia dungeon (8 direzioni, niente taglio angoli, penalita' muri).
static bool findEnemyPath(Vector3 from,Vector3 to,std::vector<Vector2>& out){
    out.clear();
    auto nearest=[&](Vector3 w){int cx=(int)(w.x/CUBE_SIZE),cz=(int)(w.z/CUBE_SIZE);
        if(dungeonCellWalkable(cx,cz))return std::pair<int,int>{cx,cz};
        for(int r=1;r<14;r++)for(int dz=-r;dz<=r;dz++)for(int dx=-r;dx<=r;dx++)
            if(dungeonCellWalkable(cx+dx,cz+dz))return std::pair<int,int>{cx+dx,cz+dz};
        return std::pair<int,int>{cx,cz};};
    auto start=nearest(from), goal=nearest(to);
    if(!dungeonCellWalkable(start.first,start.second)||!dungeonCellWalkable(goal.first,goal.second))return false;
    const float INF=1e30f; int N=DUN_X*DUN_Z;
    // Buffer scratch riusati con stamp di generazione: niente allocazioni
    // da ~700KB a ogni ripianificazione A* (performance notte).
    static std::vector<float> dist; static std::vector<int> parent;
    static std::vector<int> stamp; static int generation=0;
    if((int)dist.size()!=N){dist.assign(N,INF);parent.assign(N,-1);stamp.assign(N,0);}
    generation++; if(generation==2000000000){std::fill(stamp.begin(),stamp.end(),0);generation=1;}
    auto distAt=[&](int i)->float{return stamp[i]==generation?dist[i]:INF;};
    auto setDist=[&](int i,float v,int par){stamp[i]=generation;dist[i]=v;parent[i]=par;};
    using Node=std::tuple<float,float,int,int>;
    std::priority_queue<Node,std::vector<Node>,std::greater<Node>> pq;
    auto idx=[&](int x,int z){return x*DUN_Z+z;};
    setDist(idx(start.first,start.second),0,-1); pq.push({0,0,start.first,start.second});
    const int dirs[8][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    int expanded=0;
    while(!pq.empty()&&expanded<26000){
        auto [f,g,x,z]=pq.top();pq.pop();(void)f;expanded++;
        if(g>distAt(idx(x,z))+0.001f)continue;
        if(x==goal.first&&z==goal.second)break;
        for(auto&d:dirs){int nx=x+d[0],nz=z+d[1];
            if(!dungeonCellWalkable(nx,nz))continue;
            if(d[0]&&d[1]&&(!dungeonCellWalkable(x+d[0],z)||!dungeonCellWalkable(x,z+d[1])))continue;
            float cost=g+((d[0]&&d[1])?1.414f:1.0f);
            for(int dz=-1;dz<=1;dz++)for(int dx=-1;dx<=1;dx++)
                if((dx||dz)&&!dungeonCellWalkable(nx+dx,nz+dz))cost+=0.16f; // resta al centro corridoi
            int ni=idx(nx,nz);
            if(cost<distAt(ni)){setDist(ni,cost,idx(x,z));
                float h=hypotf((float)(goal.first-nx),(float)(goal.second-nz));
                pq.push({cost+h,cost,nx,nz});}}
    }
    int gi=idx(goal.first,goal.second);
    if(distAt(gi)>=INF/2)return false;
    std::vector<Vector2> rev;
    for(int cur=gi;cur!=-1;cur=parent[cur]){int x=cur/DUN_Z,z=cur%DUN_Z;
        rev.push_back({(x+0.5f)*CUBE_SIZE,(z+0.5f)*CUBE_SIZE});
        if(cur==idx(start.first,start.second))break;}
    std::reverse(rev.begin(),rev.end());
    // Semplifica: waypoint ogni 3 celle + ultimo, movimento fluido senza zigzag.
    for(size_t i=1;i<rev.size();i++) if(i%3==0||i+1==rev.size())out.push_back(rev[i]);
    return !out.empty();
}
static void resolveActorSeparation(Vector3 playerPos){
    // Solver posizionale: anche se steering/spawn li avvicinano, i corpi non si compenetrano.
    for(int iter=0;iter<4;iter++){
        for(size_t i=0;i<gGame.enemies.size();i++){ Enemy&a=gGame.enemies[i]; if(!a.alive)continue;
            float need=enemyRadius(a)+PLAYER_RADIUS+0.006f;
            float dx=a.pos.x-playerPos.x,dz=a.pos.z-playerPos.z,dist=hypotf(dx,dz);
            if(dist<need){ if(dist<0.0001f){dx=sinf(a.phase);dz=-cosf(a.phase);dist=1;}
                float push=need-dist; moveActorWalkable(a.pos,dx/dist*push,dz/dist*push); }
            if(gGame.boss.active&&gGame.boss.alive){
                need=enemyRadius(a)+BOSS_RADIUS*gGame.boss.scale+0.010f;
                dx=a.pos.x-gGame.boss.pos.x;dz=a.pos.z-gGame.boss.pos.z;dist=hypotf(dx,dz);
                if(dist<need){ if(dist<0.0001f){dx=sinf(a.phase+1.7f);dz=-cosf(a.phase+1.7f);dist=1;}
                    float push=need-dist; moveActorWalkable(a.pos,dx/dist*push,dz/dist*push); } }
            for(size_t j=i+1;j<gGame.enemies.size();j++){ Enemy&b=gGame.enemies[j]; if(!b.alive)continue;
                need=enemyRadius(a)+enemyRadius(b)+0.008f;
                dx=b.pos.x-a.pos.x;dz=b.pos.z-a.pos.z;
                if(dx*dx+dz*dz>=need*need)continue; // early-out senza sqrt
                dist=hypotf(dx,dz);
                if(dist<0.0001f){ float ang=a.phase+b.phase; dx=sinf(ang);dz=-cosf(ang);dist=1; }
                float push=(need-dist)*0.5f,ux=dx/dist,uz=dz/dist;
                moveActorWalkable(a.pos,-ux*push,-uz*push);
                moveActorWalkable(b.pos, ux*push, uz*push);
            }
        }
    }
}
static void printSeparationAudit(Vector3 playerPos){
    float minGap=999,minPlayerGap=999; int overlaps=0;
    for(size_t i=0;i<gGame.enemies.size();i++){ const Enemy&a=gGame.enemies[i]; if(!a.alive)continue;
        float pg=hypotf(a.pos.x-playerPos.x,a.pos.z-playerPos.z)-(enemyRadius(a)+PLAYER_RADIUS);
        minPlayerGap=std::min(minPlayerGap,pg); if(pg<-0.001f)overlaps++;
        for(size_t j=i+1;j<gGame.enemies.size();j++){ const Enemy&b=gGame.enemies[j]; if(!b.alive)continue;
            float gap=hypotf(a.pos.x-b.pos.x,a.pos.z-b.pos.z)-(enemyRadius(a)+enemyRadius(b));
            minGap=std::min(minGap,gap); if(gap<-0.001f)overlaps++; } }
    printf("SEPARATION_AUDIT enemies=%d overlaps=%d min_enemy_gap=%.4f min_player_gap=%.4f\n",
           (int)gGame.enemies.size(),overlaps,minGap==999?0:minGap,minPlayerGap==999?0:minPlayerGap);
    fflush(stdout);
}
static void spawnDungeonActors(int kind,int level,bool master){
    gGame.currentKind=kind; gGame.master=master; gGame.masterTier=master?std::clamp((level+4)/5,1,5):0;
    gGame.enemies.clear(); gGame.projectiles.clear(); gGame.boss=BossState{}; gGame.objectiveDone=false; gGame.completedRun=false; gGame.kills=0;
    gGame.runGold=0; for(int i=0;i<6;i++)gGame.runMaterials[i]=0; gGame.runGear.clear();
    int count=std::min(34,12+level*2+(master?8:0));
    if(master){ // boss noto prima degli spawn: i mostri non nascono dentro il boss
        gGame.boss.active=true; gGame.boss.alive=true;
        gGame.boss.pos={gDunAltar.x*CUBE_SIZE,CUBE_SIZE,gDunAltar.y*CUBE_SIZE};
        const BossDef& bd=BOSS_DEFS[std::clamp(kind,0,4)*5+(gGame.masterTier-1)];
        gGame.boss.defIdx=std::clamp(kind,0,4)*5+(gGame.masterTier-1);
        gGame.boss.type=bd.archetype; gGame.boss.pattern=bd.pattern; gGame.boss.weakness=bd.weakness;
        gGame.boss.name=bd.name; gGame.boss.title=bd.title; gGame.boss.scale=bd.scale;
        gGame.boss.dmgMul=bd.dmgMul; gGame.boss.speedMul=bd.speedMul;
        float ngPlus=1.0f+std::max(0,level-25)*0.06f;
        gGame.boss.maxHp=gGame.boss.hp=(620.0f+level*118.0f)*bd.hpMul*ngPlus; gGame.boss.cooldown=2.2f;
    }
    for(int attempt=0;(int)gGame.enemies.size()<count && attempt<count*24 && !gDunRooms.empty();attempt++){
        int n=(int)gGame.enemies.size();
        const DunRoom& r=gDunRooms[gameRand()%gDunRooms.size()];
        if(r.role==1) continue;
        int x=r.x+3+(int)(gameRand()%std::max(1,r.w-6)), z=r.z+3+(int)(gameRand()%std::max(1,r.d-6));
        if(!gDunCarved[dunMapIdx(x,z)]||gDunBlocked[dunMapIdx(x,z)]) continue;
        Enemy e; e.pos={(x+.5f)*CUBE_SIZE,CUBE_SIZE,(z+.5f)*CUBE_SIZE};
        e.type=n%5; e.elite=(n%9==8); // solo scheletri: 5 classi, variante dal dungeon
        if(!enemySpawnClear(e.pos,enemyRadius(e))) continue;
        float scale=(1.0f+level*0.14f)*(e.elite?2.7f:1.0f);
        float classHp=e.type==4?1.85f:(e.type==3?0.72f:(e.type==1||e.type==2?0.85f:1.0f));
        float classDmg=e.type==4?1.55f:(e.type==3?0.78f:(e.type==2?1.18f:1.0f));
        e.maxHp=e.hp=(36+gameRand()%26)*scale*classHp;
        e.dmg=(4.5f+level*1.25f)*classDmg*(e.elite?1.75f:1.0f);
        e.speed=(0.155f+gameRandf()*0.07f)*(e.type==3?1.42f:(e.type==4?0.60f:(e.type==1?0.92f:1.0f)));
        e.cooldown=gameRandf(); e.phase=gameRandf()*6.28f; e.pathTimer=gameRandf()*0.5f; e.shotCd=0.8f+gameRandf();
        gGame.enemies.push_back(e);
    }
    printf("GAME_SPAWN kind=%d level=%d master=%d enemies=%d boss=%d bossDef=%d bossName=%s pattern=%d weakness=%d\n",kind,level,master?1:0,(int)gGame.enemies.size(),gGame.boss.active?1:0,gGame.boss.defIdx,gGame.boss.name,gGame.boss.pattern,gGame.boss.weakness); fflush(stdout);
}
static void awardGearPiece(int set,int piece,bool runLoot){
    set=std::clamp(set,0,29); piece=std::clamp(piece,0,6);
    if(runLoot) gGame.runGear.push_back({set,piece}); else gGame.owned[set][piece]=true;
    gameMessage("Loot: %s - %s (%s)",GEAR_SETS[set].name,GEAR_PIECES[piece],GEAR_SETS[set].rarity);
}
static void gainXp(int hero,int amount){
    HeroState& h=gGame.heroes[hero]; h.xp+=amount;
    while(h.xp>=h.level*100){ h.xp-=h.level*100; h.level++; h.hp=HERO_DEFS[hero].hp+(h.level-1)*12; gameMessage("%s livello %d!",HERO_DEFS[hero].name,h.level); playSfx(SFX_LEVELUP); }
}
static void finishDungeonRun(bool completed,bool died,bool autotest){
    if(died){
        gameMessage("Morto: perdi loot e oro del dungeon");
        gGame.runGold=0; for(int i=0;i<6;i++)gGame.runMaterials[i]=0; gGame.runGear.clear();
        gGame.heroes[gGame.active].hp=HERO_DEFS[gGame.active].hp*0.55f;
    } else {
        gGame.gold+=gGame.runGold; for(int i=0;i<6;i++)gGame.materials[i]+=gGame.runMaterials[i];
        for(auto&gp:gGame.runGear) gGame.owned[gp.first][gp.second]=true;
        if(completed){
            int kind=gGame.currentKind; int before=gGame.dungeonLevel[kind];
            gGame.dungeonLevel[kind]++;
            int xp=45+before*12+(gGame.master?120:0);
            if(kind==4){ for(int i=0;i<4;i++)gainXp(i,xp/2); } else gainXp(std::min(kind,3),xp);
            if(gGame.master){ gGame.villageLevel=std::max(gGame.villageLevel,gGame.masterTier+1); }
            gameMessage("%s completato: livello %d -> %d",dungeonKindName(kind),before,gGame.dungeonLevel[kind]);
        }
    }
    resolveOrders(true); villageAdvance(completed); saveGame(autotest);
    gGame.runGold=0; for(int i=0;i<6;i++)gGame.runMaterials[i]=0; gGame.runGear.clear();
}
static bool gameButton(int b){ return IsGamepadAvailable(0)&&IsGamepadButtonPressed(0,b); }
static void damagePlayer(float dmg){
    if(gGame.invuln>0||gGame.rollTimer>0) return;
    playSfx(SFX_HURT);
    float mitigated=std::max(1.0f,dmg-heroDef(gGame.active)*0.22f);
    gGame.heroes[gGame.active].hp-=mitigated; gGame.invuln=0.45f; gGame.hurtFlash=0.35f; gShake=std::max(gShake,0.55f);
    if(gGame.heroes[gGame.active].hp<=0){ gGame.heroes[gGame.active].hp=0; gGame.playerDead=true; }
}
static void playerAttack(Vector3 playerPos,float yaw,bool ability){
    playSfx(SFX_SWING,ability?0.82f:1.0f);
    gGame.attackTimer=0.32f;
    { // Night 28: arco di scia arma che spazza davanti all'eroe (colore eroe/abilita')
      Color arcCol=ability?Color{150,220,255,255}:HERO_DEFS[gGame.active].accent;
      int steps=ability?30:18; float sweep=ability?2.6f:2.0f, rad=ability?0.20f:0.15f;
      for(int i=0;i<steps;i++){ float fr=steps>1?(float)i/(steps-1):0.5f;
          float a=yaw-sweep*0.5f+sweep*fr;
          Vector3 d={sinf(a),0,-cosf(a)};
          float rr=rad*(0.82f+0.30f*sinf(fr*3.1415926f)); // arco piu' largo al centro
          spawnParticle(PART_TRAIL,
              {playerPos.x+d.x*rr,playerPos.y+0.05f+0.06f*sinf(fr*3.1415926f),playerPos.z+d.z*rr},
              {d.x*0.30f,0.10f,d.z*0.30f},arcCol,ability?0.013f:0.011f,0.38f);
          if(i%3==0) spawnParticle(PART_SPARK,
              {playerPos.x+d.x*rr,playerPos.y+0.09f,playerPos.z+d.z*rr},
              {d.x*0.45f,0.16f,d.z*0.45f},Color{255,244,214,255},0.008f,0.30f); }
      if(ability) ringParticles(playerPos,Color{150,220,255,255},28,0.10f,0.012f); } if(ability)gGame.abilityCd=gGame.active==2?2.8f:(gGame.active==3?1.8f:2.2f);
    Vector3 fwd={sinf(yaw),0,-cosf(yaw)}; float range=ability?0.34f:0.20f;
    { float best=0.42f; for(auto&e:gGame.enemies){ if(!e.alive)continue;
        float dx=e.pos.x-playerPos.x,dz=e.pos.z-playerPos.z,d=hypotf(dx,dz);
        if(d<best&&d>0.001f){best=d;fwd={dx/d,0,dz/d};} } } // aim assist controller
    float dmg=heroAtk(gGame.active)*(ability?1.9f:1.0f)*(1.0f+std::min(30,gGame.combo)*0.01f);
    float d,df,s,crit,mag; gearTotals(d,df,s,crit,mag);
    bool isCrit=gameRandf()*100.0f<crit; if(isCrit) dmg*=1.7f;
    bool finisher=!ability&&(gGame.combo%3==2); if(finisher)dmg*=1.35f; // ogni 3o colpo combo
    if(finisher)ringParticles(playerPos,Color{255,196,64,255},22,0.09f,0.011f);
    for(auto&e:gGame.enemies){ if(!e.alive)continue; Vector3 to={e.pos.x-playerPos.x,0,e.pos.z-playerPos.z}; float dist=sqrtf(to.x*to.x+to.z*to.z);
        if(dist<range&&(ability||(to.x*fwd.x+to.z*fwd.z)>-0.02f)){ e.hp-=dmg; e.flash=0.14f;
            if(dist>0.001f){float kb=(ability?0.55f:(finisher?0.42f:0.24f))*(e.elite?0.35f:1.0f); e.kbx+=to.x/dist*kb; e.kbz+=to.z/dist*kb;}
            burstParticles(e.pos,Color{238,232,214,255},ability?26:14,0.55f,0.012f,0.55f);
            burstParticles(e.pos,Color{255,196,64,255},ability?12:6,0.4f,0.010f,0.45f,PART_SPARK);
            spawnDamageNumber(e.pos,dmg,isCrit||finisher); playSfx(SFX_HIT); gGame.combo++; gGame.comboTimer=2.6f;
            gHitStop=std::max(gHitStop,ability?0.055f:0.03f); gShake=std::max(gShake,ability?0.5f:0.25f);
            if(e.hp<=0){e.alive=false;gGame.kills++; playSfx(SFX_LOOT,0.9f);
            burstParticles(e.pos,Color{220,214,196,255},42,0.8f,0.014f,0.9f);
            ringParticles(e.pos,Color{255,214,110,255},18,0.05f,0.011f);
            burstParticles(e.pos,Color{255,214,80,255},16,0.35f,0.011f,1.1f,PART_LOOT);
            // Night 25: anima scheletro che sale (elite piu' densa e dorata)
            burstParticles({e.pos.x,e.pos.y+0.10f,e.pos.z},e.elite?Color{255,214,110,255}:Color{170,225,255,255},e.elite?26:12,0.16f,0.011f,1.7f,PART_RUNE);
            gGame.runGold+=e.elite?90:18;gGame.runMaterials[gameRand()%6]+=e.elite?3:1;
            if(e.elite)awardGearPiece((gGame.currentKind*5+gGame.dungeonLevel[gGame.currentKind])%30,gameRand()%7,true);} } }
    if(gGame.boss.active&&gGame.boss.alive){ float dist=hypotf(gGame.boss.pos.x-playerPos.x,gGame.boss.pos.z-playerPos.z);
            if(dist<range+0.24f*gGame.boss.scale){ float bdmg=dmg*(gGame.active==gGame.boss.weakness?1.38f:1.0f); gGame.boss.hp-=bdmg;
            Vector3 bp={gGame.boss.pos.x,gGame.boss.pos.y+0.18f*gGame.boss.scale,gGame.boss.pos.z};
            burstParticles(bp,Color{196,150,255,255},30,0.7f,0.014f,0.7f);
            spawnDamageNumber(bp,bdmg,gGame.active==gGame.boss.weakness);
            gHitStop=std::max(gHitStop,0.06f); gShake=std::max(gShake,0.7f);
            if(gGame.boss.hp<=0){ gGame.boss.alive=false; gGame.objectiveDone=true; playSfx(SFX_BOSS,0.7f); playSfx(SFX_LEVELUP);
            burstParticles(bp,Color{255,230,160,255},160,1.2f,0.016f,1.6f);
            ringParticles(gGame.boss.pos,Color{255,214,110,255},48,0.12f,0.014f);
            burstParticles(bp,Color{255,214,80,255},70,0.6f,0.013f,1.8f,PART_LOOT);
            gShake=1.6f; gHitStop=0.14f;
            int set=(gGame.currentKind*5+std::max(0,gGame.masterTier-1))%30;
            for(int i=0;i<7;i++)gGame.runGear.push_back({set,i});
            gGame.runGold+=600; gameMessage("Piano Maestro: SET COMPLETO %s garantito!",GEAR_SETS[set].name); } } }
}
static void updateGame(float dt,Vector3 playerPos,float yaw,bool inDungeon,bool nearVillage,bool autotest){
    gGame.time+=dt;
    { float fps=dt>0.0001f?1.0f/dt:60.0f; // qualita' adattiva: protegge FPS senza toccare setting
      float target=fps<28?0.45f:(fps<45?0.7f:1.0f);
      gAutoQuality+=(target-gAutoQuality)*std::min(1.0f,dt*1.5f);
      gParticleScale=gGame.particleScale*gAutoQuality; } gGame.attackTimer=std::max(0.0f,gGame.attackTimer-dt); gGame.comboTimer-=dt; if(gGame.comboTimer<=0)gGame.combo=0; gGame.abilityCd=std::max(0.0f,gGame.abilityCd-dt);
    gGame.rollTimer=std::max(0.0f,gGame.rollTimer-dt); gGame.rollCd=std::max(0.0f,gGame.rollCd-dt); gGame.hurtFlash=std::max(0.0f,gGame.hurtFlash-dt);
    if(gGame.rollTimer>0)spawnParticle(PART_TRAIL,{playerPos.x,playerPos.y+0.04f,playerPos.z},{0,0.05f,0},HERO_DEFS[gGame.active].accent,0.012f,0.45f); gGame.invuln=std::max(0.0f,gGame.invuln-dt); gGame.messageTimer=std::max(0.0f,gGame.messageTimer-dt); gGame.slowTimer=std::max(0.0f,gGame.slowTimer-dt); gGame.villageClock+=dt;
    // Aura gear: set completo/incanto = particelle orbitanti colore set
    gGame.auraTimer-=dt;
    if(gGame.auraTimer<=0){ gGame.auraTimer=0.09f; int n=ownedPieces(gGame.equippedSet);
        if(n>=4){ float a=gGame.time*2.6f; Color ac=GEAR_SETS[gGame.equippedSet].accent;
            spawnParticle(PART_TRAIL,{playerPos.x+cosf(a)*0.075f,playerPos.y+0.03f+fabsf(sinf(gGame.time*3))*0.07f,playerPos.z+sinf(a)*0.075f},
                          {0,0.06f,0},ac,0.009f,0.7f);
            if(n>=7){ spawnParticle(PART_RUNE,{playerPos.x,playerPos.y+0.02f,playerPos.z},{0,0.05f,0},GEAR_SETS[gGame.equippedSet].accent,0.010f,1.5f); spawnParticle(PART_LOOT,{playerPos.x+cosf(a+3.14f)*0.075f,playerPos.y+0.05f,playerPos.z+sinf(a+3.14f)*0.075f},
                          {0,0.10f,0},Color{255,214,110,255},0.009f,0.9f); } } }
    if(!inDungeon&&nearVillage&&gGame.auraTimer<=0.001f){
        for(int i=0;i<5;i++) spawnParticle(i%3==0?PART_LEAF:PART_FIREFLY,
            {playerPos.x+gameRandf()*2.6f-1.3f,playerPos.y+0.08f+gameRandf()*0.38f,playerPos.z+gameRandf()*2.6f-1.3f},
            {gameRandf()*0.05f-0.025f,0.025f,gameRandf()*0.05f-0.025f},
            i%3==0?Color{150,230,130,255}:Color{255,224,150,255},0.009f,3.2f);
        spawnParticle(PART_SPARK,
            {playerPos.x+gameRandf()*2.0f-1.0f,playerPos.y+0.16f+gameRandf()*0.3f,playerPos.z+gameRandf()*2.0f-1.0f},
            {0,0.05f,0},Color{255,240,190,255},0.007f,1.8f);
        if(gGame.buildStage<24)for(int i=0;i<2;i++)spawnParticle(PART_DUST, // polvere cantiere vivo
            {playerPos.x+gameRandf()*3.2f-1.6f,playerPos.y+0.10f+gameRandf()*0.35f,playerPos.z+gameRandf()*3.2f-1.6f},
            {0.02f,0.035f,0},Color{214,188,150,255},0.010f,2.4f); }
    // Ambiente dungeon denso per tipo: rune, braci, foglie, sabbia, cristalli
    if(inDungeon&&gGame.auraTimer<=0.001f){
        static const Color dunAmb[5]={{140,240,255,255},{150,255,150,255},{255,160,80,255},{210,140,255,255},{255,230,170,255}};
        static const uint8_t dunKind[5]={PART_RUNE,PART_LEAF,PART_EMBER,PART_RUNE,PART_DUST};
        int dk=std::clamp(gGame.currentKind,0,4);
        for(int i=0;i<3;i++)spawnParticle(dunKind[dk],
            {playerPos.x+gameRandf()*1.7f-0.85f,playerPos.y+0.04f+gameRandf()*0.34f,playerPos.z+gameRandf()*1.7f-0.85f},
            {0,0.045f,0},dunAmb[dk],0.009f,2.6f);
        spawnParticle(PART_SPARK,
            {playerPos.x+gameRandf()*1.2f-0.6f,playerPos.y+0.10f+gameRandf()*0.25f,playerPos.z+gameRandf()*1.2f-0.6f},
            {0,0.07f,0},dunAmb[dk],0.008f,1.6f);
    }
    // Beacon obiettivo: colonna particelle su boss / uscita dungeon
    if(inDungeon&&gGame.auraTimer<=0.001f){
        Vector3 bp=gGame.boss.active&&gGame.boss.alive?gGame.boss.pos:playerPos;
        if(gGame.boss.active&&gGame.boss.alive)
            spawnParticle(PART_LOOT,{bp.x+gameRandf()*0.1f-0.05f,bp.y+0.35f*std::max(1.0f,gGame.boss.scale),bp.z+gameRandf()*0.1f-0.05f},
                          {0,0.16f,0},Color{255,214,110,255},0.010f,1.4f); }
    if(inDungeon&&gGame.auraTimer<=0.001f)for(auto&e:gGame.enemies)if(e.alive&&e.elite)
        spawnParticle(PART_LOOT,{e.pos.x,e.pos.y+0.16f,e.pos.z},{0,0.14f,0},Color{255,196,64,255},0.011f,1.1f); // raggio loot elite
    // Dungeon Tempo: ciclo 18s, fase 0 nemici rallentati, fase 1 player accelerato
    if(inDungeon&&gGame.currentKind==4){ gGame.tempoTimer-=dt;
        if(gGame.tempoTimer<=0){ gGame.tempoTimer=9.0f; gGame.tempoPhase=1-gGame.tempoPhase;
            if(gGame.tempoPhase==0){ gameMessage("Tempo: i nemici rallentano"); ringParticles(playerPos,Color{110,230,220,255},30,0.10f,0.011f); }
            else { gameMessage("Tempo: sei accelerato, abilita' ricarica prima"); ringParticles(playerPos,Color{255,214,110,255},30,0.10f,0.011f);
                   gGame.abilityCd=std::max(0.0f,gGame.abilityCd-1.2f); } } }
    if(!inDungeon){ // tempo reale simulato: i cantieri avanzano anche guardando
        gGame.buildTimer+=dt;
        if(gGame.buildStage<24){ gGame.villageProgress+=dt/150.0f;
            if(gGame.villageProgress>=1.0f){gGame.villageProgress=0.05f;gGame.buildStage++;
                gameMessage("Villaggio: nuovo stadio cantiere %d/24 completato",gGame.buildStage);} }
    }
    // Menu controller Xbox: Back/Tab inventario, Start/P pausa-settings,
    // Y/V servizi villaggio quando vicino. LB/RB cambiano scheda nel menu.
    if(IsKeyPressed(KEY_TAB)||gameButton(GAMEPAD_BUTTON_MIDDLE_LEFT)){ gGame.menu=(gGame.menu==1?0:1); gGame.menuSel=0; playSfx(SFX_UI); }
    if(IsKeyPressed(KEY_P)||gameButton(GAMEPAD_BUTTON_MIDDLE_RIGHT)){ gGame.menu=(gGame.menu==3?0:3); gGame.menuSel=0; playSfx(SFX_UI); }
    if((IsKeyPressed(KEY_V)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_UP))&&!inDungeon&&(nearVillage||autotest)){ gGame.menu=(gGame.menu==2?0:2); gGame.menuSel=0; playSfx(SFX_UI); }
    if(gGame.menu!=0){
        int maxSel=gGame.menu==1?29:(gGame.menu==2?9:6);
        // Navigazione: D-pad, frecce, stick sinistro con ripetizione controllata
        gGame.menuRepeat-=dt; int nav=0;
        float stickY=IsGamepadAvailable(0)?GetGamepadAxisMovement(0,GAMEPAD_AXIS_LEFT_Y):0.0f;
        if(IsKeyPressed(KEY_DOWN)||gameButton(GAMEPAD_BUTTON_LEFT_FACE_DOWN))nav=1;
        else if(IsKeyPressed(KEY_UP)||gameButton(GAMEPAD_BUTTON_LEFT_FACE_UP))nav=-1;
        else if(fabsf(stickY)>0.55f&&gGame.menuRepeat<=0){nav=stickY>0?1:-1;gGame.menuRepeat=0.22f;}
        if(nav){gGame.menuSel=(gGame.menuSel+nav+maxSel+1)%(maxSel+1);playSfx(SFX_UI,1.15f);}
        if(gameButton(GAMEPAD_BUTTON_LEFT_TRIGGER_1)||gameButton(GAMEPAD_BUTTON_RIGHT_TRIGGER_1)){
            int dir=gameButton(GAMEPAD_BUTTON_RIGHT_TRIGGER_1)?1:-1;
            int tabs[3]={1,2,3}; int cur=gGame.menu==1?0:(gGame.menu==2?1:2);
            if(!nearVillage&&inDungeon)tabs[1]=1; // niente servizi in dungeon
            gGame.menu=tabs[(cur+dir+3)%3]; gGame.menuSel=0; playSfx(SFX_UI,0.9f); return; }
        int adjust=0;
        if(IsKeyPressed(KEY_RIGHT)||gameButton(GAMEPAD_BUTTON_LEFT_FACE_RIGHT))adjust=1;
        if(IsKeyPressed(KEY_LEFT)||gameButton(GAMEPAD_BUTTON_LEFT_FACE_LEFT))adjust=-1;
        if(adjust&&gGame.menu==3){
            float step=0.1f*adjust;
            if(gGame.menuSel==0)gGame.volume=std::clamp(gGame.volume+step,0.0f,1.0f);
            else if(gGame.menuSel==1)gGame.musicVolume=std::clamp(gGame.musicVolume+step,0.0f,1.0f);
            else if(gGame.menuSel==2)gGame.muted=!gGame.muted;
            else if(gGame.menuSel==3)gGame.particleScale=std::clamp(gGame.particleScale+step,0.25f,1.5f);
            else if(gGame.menuSel==4)gGame.shakeScale=std::clamp(gGame.shakeScale+step,0.0f,1.5f);
            playSfx(SFX_UI,1.3f); saveGame(autotest); }
        bool confirm=IsKeyPressed(KEY_ENTER)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_DOWN);
        if(confirm)playSfx(SFX_UI);
        if(confirm&&gGame.menu==1){ if(ownedPieces(gGame.menuSel)>0){gGame.equippedSet=gGame.menuSel;gameMessage("Equipaggiato %s (%d/7)",GEAR_SETS[gGame.menuSel].name,ownedPieces(gGame.menuSel));} }
        if(confirm&&gGame.menu==2){
            int s=gGame.menuSel;
            if(s==0){ if(gGame.gold>=80&&gGame.materials[3]>=2){gGame.gold-=80;gGame.materials[3]-=2;gGame.weaponUpgrade++;gameMessage("Fabbro: arma +%d",gGame.weaponUpgrade);}else gameMessage("Fabbro: servono 80 oro + 2 minerali"); }
            else if(s==1){ if(gGame.gold>=100&&gGame.materials[4]>=1){gGame.gold-=100;gGame.materials[4]--;gGame.enchant++;gameMessage("Incantatore: incanto livello %d",gGame.enchant);}else gameMessage("Incanto: 100 oro + 1 cristallo"); }
            else if(s==2){ int sold=0; for(int i=0;i<6;i++){int q=std::max(0,gGame.materials[i]-2);sold+=q*14;gGame.materials[i]-=q;} gGame.gold+=sold; gameMessage("Mercante: venduto per %d oro",sold); }
            else if(s==3){ if(gGame.materials[0]>=2&&gGame.materials[1]>=1){gGame.materials[0]-=2;gGame.materials[1]--;gGame.potions++;gameMessage("Cucina: pozione pronta (%d)",gGame.potions);}else gameMessage("Cucina: 2 funghi + 1 carne"); }
            else if(s==4){ int done=(gGame.kills>=25)+(gGame.kills>=100)+(gGame.villageLevel>=3)+(gGame.villageLevel>=6)+(gGame.buildStage>=12)+(gGame.buildStage>=24);
                if(done>gGame.missionsClaimed){ int reward=(done-gGame.missionsClaimed)*180; gGame.missionsClaimed=done; gGame.gold+=reward;
                    burstParticles(playerPos,Color{255,214,110,255},50,0.5f,0.012f,1.2f,PART_LOOT);
                    gameMessage("Bacheca: %d missioni, +%d oro",done,reward); }
                else gameMessage("Bacheca: kill %d, villaggio Lv%d, cantiere %d/24",gGame.kills,gGame.villageLevel,gGame.buildStage); }
            else if(s==5){ int i=(gGame.active+1)%4; gGame.orders[i]=(gGame.orders[i]+1)%6; gameMessage("Ordine %s: raccogli %s",HERO_DEFS[i].name,ORDER_NAMES[gGame.orders[i]]); }
            else if(s==6){ resolveOrders(false); }
            else if(s==7){ if(gGame.gold>=30){gGame.gold-=30;
                    for(int i=0;i<4;i++)gGame.heroes[i].hp=HERO_DEFS[i].hp+(gGame.heroes[i].level-1)*12;
                    burstParticles(playerPos,Color{120,255,150,255},60,0.4f,0.012f,1.2f,PART_HEAL);
                    playSfx(SFX_POTION); gameMessage("Guaritore: party curato");
                } else gameMessage("Guaritore: servono 30 oro"); }
            else if(s==8){ if(gGame.materials[2]>=5&&gGame.materials[1]>=3){
                    gGame.materials[2]-=5;gGame.materials[1]-=3;gGame.potions+=2;
                    gGame.villageProgress+=0.5f;
                    if(gGame.villageProgress>=1.0f&&gGame.buildStage<24){gGame.villageProgress-=1.0f;gGame.buildStage++;}
                    burstParticles(playerPos,Color{255,190,120,255},90,0.7f,0.013f,1.5f,PART_LOOT);
                    playSfx(SFX_LEVELUP); gameMessage("Festa villaggio: +2 pozioni, cantiere avanza");
                } else gameMessage("Festa: servono 5 foglie + 3 carne"); }
            else { gGame.menu=0; }
            saveGame(autotest);
        }
        if(confirm&&gGame.menu==3){
            if(gGame.menuSel==2)gGame.muted=!gGame.muted;
            else if(gGame.menuSel==5){saveGame(autotest);gameMessage("Salvataggio scritto (v2 + backup)");}
            else if(gGame.menuSel==6)gGame.menu=0;
            saveGame(autotest); }
        if(IsKeyPressed(KEY_ESCAPE)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_RIGHT))gGame.menu=0;
        return;
    }
    // Selezione personaggio fuori dungeon; switch solo Piano Maestro
    bool prev=IsKeyPressed(KEY_ONE)||gameButton(GAMEPAD_BUTTON_LEFT_TRIGGER_1);
    bool next=gameButton(GAMEPAD_BUTTON_RIGHT_TRIGGER_1);
    if(IsKeyPressed(KEY_TWO))gGame.active=1; if(IsKeyPressed(KEY_THREE))gGame.active=2; if(IsKeyPressed(KEY_FOUR))gGame.active=3;
    if(prev||next){ if(!inDungeon||gGame.master){ gGame.active=(gGame.active+(next?1:3))%4; gameMessage("Personaggio: %s (%s)",HERO_DEFS[gGame.active].name,HERO_DEFS[gGame.active].element); }
        else gameMessage("Switch solo nei Piani Maestri"); }
    if(IsKeyPressed(KEY_J)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_LEFT)) playerAttack(playerPos,yaw,false);
    if((IsKeyPressed(KEY_L)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_UP)||gameButton(GAMEPAD_BUTTON_RIGHT_TRIGGER_2))&&gGame.abilityCd<=0) playerAttack(playerPos,yaw,true);
    if((IsKeyPressed(KEY_K)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_RIGHT)||gameButton(GAMEPAD_BUTTON_LEFT_TRIGGER_2))&&gGame.rollCd<=0){gGame.rollTimer=0.32f;gGame.rollCd=0.75f;playSfx(SFX_SWING,1.35f);}
    if((IsKeyPressed(KEY_H)||gameButton(GAMEPAD_BUTTON_LEFT_FACE_RIGHT))&&gGame.potions>0){gGame.potions--;gGame.heroes[gGame.active].hp=std::min(HERO_DEFS[gGame.active].hp+(gGame.heroes[gGame.active].level-1)*12,gGame.heroes[gGame.active].hp+45);gameMessage("Pozione usata"); playSfx(SFX_POTION); burstParticles(playerPos,Color{120,255,150,255},36,0.3f,0.011f,1.0f,PART_HEAL);}
    if(!inDungeon) return;
    // Eventi dungeon periodici: santuario/imboscata/mercante/trappole/segreto/elite
    gGame.eventTimer-=dt;
    if(gGame.eventTimer<=0){ gGame.eventTimer=34.0f+gameRandf()*22.0f;
        int ev=gameRand()%6;
        if(ev==0){ float heal=35.0f;
            gGame.heroes[gGame.active].hp=std::min(HERO_DEFS[gGame.active].hp+(gGame.heroes[gGame.active].level-1)*12,
                                                  gGame.heroes[gGame.active].hp+heal);
            burstParticles(playerPos,Color{150,255,190,255},70,0.45f,0.012f,1.4f,PART_HEAL);
            playSfx(SFX_POTION); gameMessage("Evento: santuario, +35 HP"); }
        else if(ev==1){ int spawned=0;
            for(int k=0;k<3;k++){ Enemy e; float a=k*2.1f+gameRandf();
                e.pos={playerPos.x+sinf(a)*0.42f,CUBE_SIZE,playerPos.z-cosf(a)*0.42f};
                e.type=k%5; if(!dungeonWalkableWorld(e.pos.x,e.pos.z)||!enemySpawnClear(e.pos,enemyRadius(e)))continue;
                int lvl=gGame.dungeonLevel[gGame.currentKind];
                e.maxHp=e.hp=42*(1.0f+lvl*0.14f); e.dmg=4.5f+lvl*1.25f; e.speed=0.18f;
                e.cooldown=0.5f; e.phase=a; e.pathTimer=0.15f; e.shotCd=1.1f;
                gGame.enemies.push_back(e); spawned++; }
            playSfx(SFX_BOSS,1.25f); gameMessage("Evento: imboscata, %d scheletri!",spawned); }
        else if(ev==2){ int gold=60+gameRand()%90; gGame.runGold+=gold;
            burstParticles(playerPos,Color{255,214,110,255},50,0.4f,0.011f,1.1f,PART_LOOT);
            playSfx(SFX_LOOT); gameMessage("Evento: mercante errante, +%d oro run",gold); }
        else if(ev==3){ damagePlayer(9.0f); gGame.runMaterials[gameRand()%6]+=3;
            burstParticles(playerPos,Color{255,120,80,255},45,0.6f,0.012f,0.8f,PART_EMBER);
            gameMessage("Evento: trappola! -HP ma +3 materiali"); }
        else if(ev==4){ int mat=gameRand()%6; gGame.runMaterials[mat]+=4;
            ringParticles(playerPos,Color{170,240,255,255},30,0.09f,0.011f);
            playSfx(SFX_LOOT,1.2f); gameMessage("Evento: segreto, +4 %s",MATERIAL_NAMES[mat]); }
        else { Enemy e; float a=gameRandf()*6.28318f;
            e.pos={playerPos.x+sinf(a)*0.5f,CUBE_SIZE,playerPos.z-cosf(a)*0.5f};
            e.type=gameRand()%5; e.elite=true;
            if(dungeonWalkableWorld(e.pos.x,e.pos.z)&&enemySpawnClear(e.pos,enemyRadius(e))){
                int lvl=gGame.dungeonLevel[gGame.currentKind];
                e.maxHp=e.hp=150*(1.0f+lvl*0.16f); e.dmg=(6.0f+lvl*1.6f); e.speed=0.16f;
                e.cooldown=0.6f; e.phase=a; e.pathTimer=0.15f; e.shotCd=1.0f;
                gGame.enemies.push_back(e);
                burstParticles(e.pos,Color{255,196,64,255},60,0.6f,0.013f,1.0f,PART_EMBER);
                playSfx(SFX_BOSS,1.1f); gameMessage("Evento: scheletro elite in arrivo!"); } }
    }
    int pathBudget=3; // max 3 ripianificazioni A* per frame
    for(auto&e:gGame.enemies){ if(!e.alive)continue; e.cooldown-=dt; e.shotCd-=dt; e.pathTimer-=dt; e.flash=std::max(0.0f,e.flash-dt);
        if(fabsf(e.kbx)+fabsf(e.kbz)>0.001f){moveActorWalkable(e.pos,e.kbx*dt,e.kbz*dt); float dec=expf(-7.0f*dt); e.kbx*=dec; e.kbz*=dec;}
        float dx=playerPos.x-e.pos.x,dz=playerPos.z-e.pos.z,dist=hypotf(dx,dz);
        bool ranged=(e.type==1||e.type==2);
        float stopDist=enemyRadius(e)+PLAYER_RADIUS+(ranged?0.30f:0.012f);
        float vx=0,vz=0;
        if(dist<1.35f){
            bool los=dungeonLineOfSight(e.pos,playerPos);
            Vector3 target=playerPos;
            if(!los||dist>0.55f){ // A* attorno a muri/props, ripianifica sfalsato
                if(e.pathTimer<=0){
                    if(pathBudget<=0){e.pathTimer=0.12f;}
                    else{pathBudget--;e.pathTimer=0.45f+fmodf(e.phase,0.35f);
                    std::vector<Vector2> np;
                    if(findEnemyPath(e.pos,playerPos,np)){e.path=std::move(np);e.pathIdx=0;}}}
                while(e.pathIdx<e.path.size()&&hypotf(e.path[e.pathIdx].x-e.pos.x,e.path[e.pathIdx].y-e.pos.z)<CUBE_SIZE*2.2f)e.pathIdx++;
                if(e.pathIdx<e.path.size())target={e.path[e.pathIdx].x,e.pos.y,e.path[e.pathIdx].y};
            }
            float tx=target.x-e.pos.x,tz=target.z-e.pos.z,td=hypotf(tx,tz);
            if(td>0.001f&&(dist>stopDist||!los)){vx+=tx/td;vz+=tz/td;}
            if(ranged&&los&&dist<0.24f&&dist>0.001f){vx-=dx/dist*1.2f;vz-=dz/dist*1.2f;} // arciere/mago mantengono distanza
            if(ranged&&los&&dist<0.62f&&e.shotCd<=0){ // proiettile scheletro
                e.shotCd=e.type==1?1.55f:2.05f;
                Projectile pr; pr.pos={e.pos.x,e.pos.y+0.085f,e.pos.z};
                float lead=0.55f; pr.vel={dx/dist*lead,0,dz/dist*lead};
                pr.dmg=e.dmg*(e.type==2?1.15f:0.9f); pr.life=1.6f;
                pr.color=e.type==1?Color{255,240,190,255}:Color{170,220,255,255};
                gGame.projectiles.push_back(pr);
            }
        }
        for(const auto&o:gGame.enemies){ if(!o.alive||&o==&e)continue;
            float ox=e.pos.x-o.pos.x,oz=e.pos.z-o.pos.z;
            if(ox*ox+oz*oz>0.09f)continue; // early-out: separazione solo vicini veri
            float od=hypotf(ox,oz);
            float range=enemyRadius(e)+enemyRadius(o)+0.055f;
            if(od<range){ if(od<0.0001f){ox=sinf(e.phase);oz=-cosf(e.phase);od=1;}
                float w=(range-od)/range; vx+=(ox/od)*w*1.8f+(-oz/od)*w*0.45f; vz+=(oz/od)*w*1.8f+(ox/od)*w*0.45f; } }
        if(gGame.boss.active&&gGame.boss.alive){
            float ox=e.pos.x-gGame.boss.pos.x,oz=e.pos.z-gGame.boss.pos.z,od=hypotf(ox,oz);
            float range=enemyRadius(e)+BOSS_RADIUS*gGame.boss.scale+0.07f;
            if(od<range&&od>0.0001f){ float w=(range-od)/range; vx+=(ox/od)*w*2.2f; vz+=(oz/od)*w*2.2f; } }
        float vl=hypotf(vx,vz);
        if(vl>0.001f){ float tf=(gGame.currentKind==4&&gGame.tempoPhase==0)?0.45f:1.0f; float step=e.speed*tf*dt/std::max(1.0f,vl);
            moveActorWalkable(e.pos,vx*step,vz*step); } }
    for(auto&pr:gGame.projectiles){ if(!pr.alive)continue; pr.life-=dt;
        pr.pos.x+=pr.vel.x*dt; pr.pos.z+=pr.vel.z*dt;
        if(gameRandf()<gAutoQuality)spawnParticle(PART_TRAIL,pr.pos,{0,0.02f,0},pr.color,0.010f,0.32f);
        if(pr.life<=0||!dungeonWalkableWorld(pr.pos.x,pr.pos.z))pr.alive=false;
        else if(hypotf(pr.pos.x-playerPos.x,pr.pos.z-playerPos.z)<PLAYER_RADIUS+0.018f){damagePlayer(pr.dmg);pr.alive=false;} }
    if(gGame.projectiles.size()>220)gGame.projectiles.erase(gGame.projectiles.begin(),
        gGame.projectiles.begin()+(gGame.projectiles.size()-220));
    gGame.projectiles.erase(std::remove_if(gGame.projectiles.begin(),gGame.projectiles.end(),
        [](const Projectile&pr){return !pr.alive;}),gGame.projectiles.end());
    if(gGame.boss.active&&gGame.boss.alive){ BossState&b=gGame.boss; b.cooldown-=dt; b.phase=b.hp>b.maxHp*0.66f?0:(b.hp>b.maxHp*0.33f?1:2);
        float dx=playerPos.x-b.pos.x,dz=playerPos.z-b.pos.z,dist=hypotf(dx,dz);
        float bossDmg=(20.0f+gGame.dungeonLevel[gGame.currentKind]*2.6f)*b.dmgMul*(b.phase==2?1.25f:1.0f);
        if(b.chargeTimer>0){ b.chargeTimer-=dt;
            moveActorWalkable(b.pos,b.chargeDir.x*(0.62f+b.phase*0.12f)*dt,b.chargeDir.z*(0.62f+b.phase*0.12f)*dt);
            if(dist<BOSS_RADIUS*b.scale+PLAYER_RADIUS+0.05f)damagePlayer(bossDmg*1.15f);
        } else if(b.telegraph>0){ b.telegraph-=dt;
            if(b.telegraph<=0){
                if(b.pattern==0){ if(dist<0.46f*b.scale)damagePlayer(bossDmg); }
                else if(b.pattern==1){ for(int k=0;k<10+b.phase*4;k++){float a=k*6.28318f/(10+b.phase*4)+b.phase;
                        Projectile pr;pr.pos={b.pos.x,b.pos.y+0.16f,b.pos.z};pr.vel={sinf(a)*0.42f,0,-cosf(a)*0.42f};
                        pr.dmg=bossDmg*0.62f;pr.life=1.8f;pr.color=BOSS_DEFS[b.defIdx].glow;gGame.projectiles.push_back(pr);} }
                else if(b.pattern==2){ if(dist>0.001f){b.chargeDir={dx/dist,0,dz/dist};b.chargeTimer=0.72f;} }
                else if(b.pattern==3){ int spawned=0;
                    for(int k=0;k<3+b.phase&&spawned<5;k++){ Enemy e; float a=k*2.1f+gGame.time;
                        e.pos={b.pos.x+sinf(a)*0.34f*b.scale,CUBE_SIZE,b.pos.z-cosf(a)*0.34f*b.scale};
                        e.type=k%5; e.elite=false; if(!dungeonWalkableWorld(e.pos.x,e.pos.z)||!enemySpawnClear(e.pos,enemyRadius(e)))continue;
                        int lvl=gGame.dungeonLevel[gGame.currentKind]; float sc=1.0f+lvl*0.14f;
                        e.maxHp=e.hp=38*sc;e.dmg=(4.5f+lvl*1.25f);e.speed=0.17f;e.cooldown=0.6f;e.phase=a;e.pathTimer=0.2f;e.shotCd=1.2f;
                        gGame.enemies.push_back(e);spawned++; }
                    gameMessage("%s evoca %d scheletri",b.name,spawned); }
                else if(b.pattern==4){ for(int k=-1;k<=1;k++){float a=atan2f(dx,-dz)+k*0.22f;
                        Projectile pr;pr.pos={b.pos.x,b.pos.y+0.22f,b.pos.z};pr.vel={sinf(a)*0.68f,0,-cosf(a)*0.68f};
                        pr.dmg=bossDmg*0.78f;pr.life=1.5f;pr.color=BOSS_DEFS[b.defIdx].glow;gGame.projectiles.push_back(pr);} }
                else { gGame.slowTimer=2.4f; if(dist<0.55f*b.scale)damagePlayer(bossDmg*0.55f);
                    gameMessage("Il tempo rallenta: movimento ridotto"); }
            }
        } else if(dist<0.95f&&dist>BOSS_RADIUS*b.scale+PLAYER_RADIUS+0.04f){
            float sp=(0.052f+b.phase*0.016f)*b.speedMul;
            moveActorWalkable(b.pos,dx/dist*sp*dt,dz/dist*sp*dt); }
        if(b.cooldown<=0&&dist<0.85f&&b.chargeTimer<=0){b.cooldown=b.phase==2?1.9f:(b.phase==1?2.5f:3.1f);b.telegraph=0.85f;
            gameMessage("%s: %s! Debolezza %s",b.name,BOSS_PATTERN_NAMES[b.pattern],HERO_DEFS[b.weakness].name); playSfx(SFX_BOSS);} }
    if(gGame.boss.active&&gGame.boss.alive){ BossState&bb=gGame.boss;
        int ph=bb.hp<bb.maxHp*0.33f?2:(bb.hp<bb.maxHp*0.66f?1:0); bb.phase=ph;
        if(bb.lastPhase>=0&&ph>bb.lastPhase){ gameMessage("%s entra in fase %d!",bb.name,ph+1);
            Vector3 bp={bb.pos.x,bb.pos.y+0.22f*bb.scale,bb.pos.z};
            burstParticles(bp,BOSS_DEFS[bb.defIdx].glow,90,0.9f,0.014f,1.2f);
            ringParticles(bb.pos,BOSS_DEFS[bb.defIdx].accent,36,0.14f,0.013f);
            gShake=std::max(gShake,0.9f); gHitStop=std::max(gHitStop,0.08f); }
        bb.lastPhase=ph;
        bb.auraTimer-=dt;
        if(bb.auraTimer<=0){ bb.auraTimer=0.06f;
            float a=gameRandf()*6.2831853f, rr=0.16f*bb.scale;
            spawnParticle(PART_TRAIL,{bb.pos.x+cosf(a)*rr,bb.pos.y+gameRandf()*0.30f*bb.scale,bb.pos.z+sinf(a)*rr},
                          {0,0.10f,0},BOSS_DEFS[bb.defIdx].glow,0.011f,0.9f);
            spawnParticle(PART_RUNE,{bb.pos.x,bb.pos.y+0.04f,bb.pos.z},{0,0.06f,0},BOSS_DEFS[bb.defIdx].glow,0.013f,1.8f);
            if(ph==2) spawnParticle(PART_EMBER,{bb.pos.x+gameRandf()*0.2f-0.1f,bb.pos.y+0.05f,bb.pos.z+gameRandf()*0.2f-0.1f},
                          {0,0.22f,0},Color{255,90,60,255},0.010f,1.0f); } }
    resolveActorSeparation(playerPos);
    for(auto&e:gGame.enemies){ if(!e.alive)continue;
        float dist=hypotf(playerPos.x-e.pos.x,playerPos.z-e.pos.z);
        if(dist<enemyRadius(e)+PLAYER_RADIUS+0.030f&&e.cooldown<=0){e.cooldown=1.05f;damagePlayer(e.dmg);} }
}
// --- Disegno voxel attori ---
static void voxBox(Vector3 base,float x,float y,float z,float sx,float sy,float sz,Color c){
    DrawCube(Vector3{base.x+x,base.y+y,base.z+z},sx,sy,sz,c);
}
static bool gearTypeHas(const GearSetDef&g,const char* word){ return strstr(g.type,word)!=nullptr; }
static void drawHero(Vector3 pos,float yaw,int hero,float walkPhase,bool attacking,bool ghost=false,int gearOverride=-1){
    const HeroDef&h=HERO_DEFS[hero];
    int setIdx=gearOverride>=0?std::clamp(gearOverride,0,29):gGame.equippedSet;
    const GearSetDef&g=GEAR_SETS[setIdx];
    auto has=[&](int piece){ return ghost||gearOverride>=0||gGame.owned[setIdx][piece]; };
    float s=0.011f; float bob=fabsf(sinf(walkPhase))*0.006f; Vector3 b={pos.x,pos.y+bob,pos.z};
    float fx=sinf(yaw),fz=-cosf(yaw),rx=cosf(yaw),rz=sinf(yaw);
    auto P=[&](float side,float up,float fwd){return Vector3{b.x+rx*side*s+fx*fwd*s,b.y+up*s,b.z+rz*side*s+fz*fwd*s};};
    auto box=[&](float side,float up,float fwd,float sx,float sy,float sz,Color c){
        DrawCube(P(side,up,fwd),std::max(sx,sz)*s,sy*s,std::max(sx,sz)*s,c); };
    // box orientata approssimata: lato/profondita' ruotano col personaggio tramite centro P.
    Color main=ghost?Color{h.main.r,h.main.g,h.main.b,170}:h.main;
    Color cloth=Color{58,48,62,255};
    float leg=sinf(walkPhase)*0.7f;
    // Gambe + STIVALI (pezzo 5): forma/colore per set, gemma rarita' sul davanti
    DrawCube(P(-1.1f,1.55f,leg),2*s,3.1*s,2*s,has(3)?g.secondary:cloth);
    DrawCube(P(1.1f,1.55f,-leg),2*s,3.1*s,2*s,has(3)?g.secondary:cloth);
    if(has(5)){ DrawCube(P(-1.1f,0.45f,leg+0.45f),2.3*s,0.9*s,3.0*s,g.primary);
        DrawCube(P(1.1f,0.45f,-leg+0.45f),2.3*s,0.9*s,3.0*s,g.primary);
        DrawCube(P(-1.1f,0.95f,leg+1.35f),1.2*s,0.45*s,0.5*s,g.accent);
        DrawCube(P(1.1f,0.95f,-leg+1.35f),1.2*s,0.45*s,0.5*s,g.accent);
        if(setIdx%3==0){DrawCube(P(-1.1f,1.35f,leg),2.45*s,0.55*s,2.45*s,g.accent);
                        DrawCube(P(1.1f,1.35f,-leg),2.45*s,0.55*s,2.45*s,g.accent);} }
    // CORAZZA (pezzo 3): piastra, emblema, cintura, mantello per set pari
    if(has(3)){ DrawCube(P(0,4.4f,0),4.35*s,3.5*s,2.75*s,g.primary);
        DrawCube(P(0,4.65f,1.48f),3.25*s,2.5*s,.55*s,g.accent);
        DrawCube(P(0,4.65f,1.82f),1.15*s,1.15*s,.35*s,g.secondary);
        DrawCube(P(0,2.85f,0),4.5*s,.75*s,2.9*s,g.secondary);
        DrawCube(P(0,2.85f,1.55f),1.0*s,.8*s,.35*s,GOLD);
        if(setIdx%2==0)DrawCube(P(0,4.0f,-1.75f),4.0*s,5.2*s,.55*s,g.secondary);
        for(int i=-1;i<=1;i++)DrawCube(P(i*1.35f,5.75f,1.55f),.55*s,.55*s,.3*s,WHITE);
    } else DrawCube(P(0,4.4f,0),4.2*s,3.4*s,2.6*s,main);
    // SPALLACCI (pezzo 4): punte/corna/cristalli a rotazione per set
    if(has(4)){ for(int side=-1;side<=1;side+=2){
        DrawCube(P(side*2.85f,5.85f,0),2.15*s,1.55*s,2.55*s,g.secondary);
        DrawCube(P(side*2.85f,6.75f,0),1.55*s,.55*s,1.9*s,g.accent);
        int deco=setIdx%4;
        if(deco==0)DrawCube(P(side*3.65f,7.35f,0),.6*s,1.65*s,.6*s,g.accent);
        else if(deco==1)DrawCube(P(side*2.85f,7.45f,-.5f),.85*s,1.5*s,.85*s,g.accent);
        else if(deco==2){DrawCube(P(side*2.35f,7.15f,.75f),.5*s,1.0*s,.5*s,WHITE);
                         DrawCube(P(side*3.35f,7.15f,-.75f),.5*s,1.0*s,.5*s,g.accent);}
        else DrawCube(P(side*2.85f,6.15f,1.38f),1.25*s,.9*s,.35*s,g.accent);
    } }
    float arm=attacking?-2.4f:sinf(walkPhase)*0.5f;
    DrawCube(P(-2.9f,3.7f,-arm*.4f),1.4*s,3*s,1.4*s,has(3)?g.primary:main);
    DrawCube(P(2.9f,3.7f,arm),1.4*s,3*s,1.4*s,has(3)?g.primary:main);
    DrawCube(P(-2.9f,2.15f,-arm*.4f),1.55*s,.7*s,1.55*s,g.secondary);
    DrawCube(P(2.9f,2.15f,arm),1.55*s,.7*s,1.55*s,g.secondary);
    // Testa + ELMO (pezzo 2): 5 sagome uniche a rotazione sui 30 set
    DrawCube(P(0,7.2f,0),3.2*s,2.8*s,3*s,Color{232,184,144,255});
    DrawCube(P(-.8f,7.3f,1.55f),.45*s,.45*s,.2*s,Color{30,24,34,255});
    DrawCube(P(.8f,7.3f,1.55f),.45*s,.45*s,.2*s,Color{30,24,34,255});
    if(has(2)){ int style=setIdx%5;
        DrawCube(P(0,8.75f,0),3.75*s,1.15*s,3.55*s,g.primary);
        DrawCube(P(0,7.65f,1.62f),3.3*s,.55*s,.35*s,g.accent);
        if(style==0){DrawCube(P(0,9.85f,-.35f),.8*s,1.65*s,3.0*s,g.accent);} // cresta
        else if(style==1){for(int side=-1;side<=1;side+=2)DrawCube(P(side*2.05f,9.15f,0),.65*s,2.0*s,.65*s,g.accent);} // corna
        else if(style==2){DrawCube(P(0,9.75f,-.7f),2.5*s,1.55*s,2.5*s,g.secondary);
                          DrawCube(P(0,10.75f,-.7f),1.25*s,.8*s,1.25*s,g.accent);} // cappuccio/cappello
        else if(style==3){for(int i=-1;i<=1;i++)DrawCube(P(i*1.25f,9.75f,0),.65*s,1.45*s,.65*s,i==0?WHITE:g.accent);} // corona
        else {DrawCube(P(0,9.55f,-.45f),1.0*s,2.0*s,1.0*s,g.accent);
              DrawCube(P(0,10.75f,-.45f),1.35*s,.7*s,1.35*s,WHITE);} // cristallo
        DrawCube(P(0,8.25f,1.72f),.8*s,.8*s,.3*s,g.accent);
    } else DrawCube(P(0,8.85f,-.25f),3.45*s,.8*s,3.25*s,h.main);
    // ARMA (pezzo 0): sagoma dal tipo del set (reference Minecraft Dungeons)
    if(has(0)){ float swing=attacking?2.35f:0.55f; float hx=3.85f,hy=4.15f;
        if(gearTypeHas(g,"Arco")){ for(int i=0;i<6;i++){float yy=2.2f+i*1.05f,zz=swing-fabsf(i-2.5f)*.48f;
                DrawCube(P(hx,yy,zz),.48*s,1.1*s,.48*s,g.secondary);}
            DrawCube(P(hx,4.8f,swing-1.15f),.18*s,5.2*s,.18*s,WHITE);
            DrawCube(P(hx,4.8f,swing+.65f),.35*s,.35*s,2.4*s,g.accent);
        }else if(gearTypeHas(g,"Bastone")||gearTypeHas(g,"Artefatto")||gearTypeHas(g,"Liuto")){
            DrawCube(P(hx,4.9f,swing),.62*s,6.2*s,.62*s,g.secondary);
            DrawCube(P(hx,8.35f,swing),1.45*s,1.45*s,1.45*s,g.accent);
            DrawCube(P(hx,8.35f,swing+.8f),.75*s,.75*s,.4*s,WHITE);
            DrawCube(P(hx,2.15f,swing),1.25*s,.55*s,.55*s,g.primary);
        }else if(gearTypeHas(g,"Martello")||gearTypeHas(g,"Piccone")||gearTypeHas(g,"Mazza")){
            DrawCube(P(hx,4.7f,swing),.7*s,5.8*s,.7*s,g.secondary);
            DrawCube(P(hx,7.85f,swing),3.25*s,1.95*s,1.95*s,g.primary);
            DrawCube(P(hx,7.85f,swing+1.05f),2.0*s,.85*s,.35*s,g.accent);
        }else if(gearTypeHas(g,"Pugnali")||gearTypeHas(g,"Sciabole")||gearTypeHas(g,"Asce")){
            for(int side=-1;side<=1;side+=2){float ax=side*3.8f,az=side<0?-arm*.4f:swing;
                DrawCube(P(ax,3.35f,az+.55f),.5*s,3.4*s,.5*s,g.accent);
                DrawCube(P(ax,5.35f,az+.75f),.85*s,1.0*s,.4*s,WHITE);
                DrawCube(P(ax,1.85f,az+.35f),1.25*s,.5*s,.5*s,g.secondary);}
        }else if(gearTypeHas(g,"Falce")||gearTypeHas(g,"Lancia")||gearTypeHas(g,"Tridente")||gearTypeHas(g,"Clessidra")){
            DrawCube(P(hx,5.1f,swing),.58*s,7.0*s,.58*s,g.secondary);
            DrawCube(P(hx,8.95f,swing+.35f),.75*s,1.7*s,.75*s,g.accent);
            DrawCube(P(hx-1.05f,8.45f,swing+.2f),.45*s,1.25*s,.45*s,WHITE);
            DrawCube(P(hx+1.05f,8.45f,swing+.2f),.45*s,1.25*s,.45*s,WHITE);
            if(gearTypeHas(g,"Falce"))DrawCube(P(hx+1.55f,9.15f,swing),2.6*s,.6*s,.5*s,g.accent);
        }else{ // spada / spadone / lame
            DrawCube(P(hx,5.25f,swing),.72*s,5.6*s,.72*s,g.accent);
            DrawCube(P(hx,8.35f,swing+.35f),1.15*s,1.35*s,.55*s,WHITE);
            DrawCube(P(hx,2.55f,swing-.25f),1.85*s,.62*s,.62*s,g.secondary);
            DrawCube(P(hx,1.85f,swing-.45f),.85*s,.85*s,.85*s,g.primary);
            for(int i=0;i<3;i++)DrawCube(P(hx,4.15f+i*1.25f,swing+.42f),.38*s,.55*s,.25*s,WHITE);
        }
    }
    // SCUDO/offhand (pezzo 1): torre, tondo, libro/artefatto a rotazione
    if(has(1)){ int style=setIdx%3;
        if(style==0){DrawCube(P(-4.05f,4.35f,.85f),.75*s,4.6*s,3.45*s,g.secondary);
            DrawCube(P(-4.52f,4.55f,.85f),.38*s,3.0*s,2.0*s,g.accent);
            DrawCube(P(-4.72f,4.55f,.85f),.3*s,1.15*s,1.15*s,WHITE);}
        else if(style==1){DrawCube(P(-4.0f,4.45f,.85f),.7*s,3.7*s,3.7*s,g.primary);
            DrawCube(P(-4.45f,4.45f,.85f),.4*s,2.35*s,2.35*s,g.accent);
            DrawCube(P(-4.7f,4.45f,.85f),.35*s,1.0*s,1.0*s,g.secondary);}
        else{DrawCube(P(-3.95f,4.15f,.9f),1.15*s,2.5*s,2.0*s,g.secondary);
            DrawCube(P(-4.6f,4.35f,.9f),.35*s,1.7*s,1.35*s,WHITE);
            DrawCube(P(-4.82f,4.35f,.9f),.25*s,.8*s,.8*s,g.accent);}
    }
    // TALISMANO (pezzo 6): gemma sul petto + orbita luminosa
    if(has(6)){ DrawCube(P(0,5.55f,1.98f),1.0*s,1.0*s,.38*s,h.accent);
        DrawCube(P(0,5.55f,2.22f),.55*s,.55*s,.25*s,WHITE);
        float a=gGame.time*2.4f+hero;
        DrawCube(P(sinf(a)*3.15f,6.35f+sinf(a*2)*.45f,cosf(a)*2.35f),.62*s,.62*s,.62*s,g.accent);
    }

    // --- FIRMA UNICA SET: glifo 5 bit dal setIdx, rarita', stendardo, frammenti ---
    {
        int rarityTier=!strcmp(g.rarity,"Mitico")?5:!strcmp(g.rarity,"Leggendario")?4:
                       !strcmp(g.rarity,"Epico")?3:!strcmp(g.rarity,"Raro")?2:
                       !strcmp(g.rarity,"Non comune")?1:0;
        // Glifo petto: 5 cubetti accesi/spenti = identita' visiva dei 30 set
        if(has(3)) for(int i=0;i<5;i++){
            bool on=((setIdx+1)>>i)&1;
            DrawCube(P(-1.3f+i*0.65f,3.62f,1.72f),0.44f*s,0.44f*s,0.22f*s,
                     on?g.accent:Color{44,40,58,255}); }
        // Gemme rarita' sulla cintura: 1..6
        if(has(3)) for(int i=0;i<=rarityTier;i++)
            DrawCube(P((i-rarityTier*0.5f)*0.72f,2.85f,1.78f),0.4f*s,0.4f*s,0.24f*s,
                     i==rarityTier?WHITE:GOLD);
        // Stendardo schiena per set Epico+: asta, drappo a strisce, emblema
        if(rarityTier>=3&&has(3)){
            DrawCube(P(-2.55f,7.6f,-2.15f),0.34f*s,7.6f*s,0.34f*s,Color{92,64,40,255});
            DrawCube(P(-2.55f,11.65f,-2.15f),0.72f*s,0.72f*s,0.72f*s,GOLD);
            for(int i=0;i<4;i++)
                DrawCube(P(-1.55f,10.55f-i*1.05f,-2.2f+sinf(gGame.time*3.0f+i+setIdx)*0.14f),
                         1.75f*s,0.95f*s,0.24f*s,i%2?g.secondary:g.primary);
            DrawCube(P(-1.55f,9.5f,-2.42f),0.72f*s,0.72f*s,0.2f*s,g.accent);
        }
        // Frammenti orbitanti: numero = rarita', forma/colore dal set
        if(has(6)&&rarityTier>=2){
            int shards=rarityTier+1;
            for(int i=0;i<shards;i++){ float a=gGame.time*1.9f+i*6.28318f/shards+setIdx;
                DrawCube(P(sinf(a)*4.15f,6.9f+sinf(a*2.0f)*0.85f,cosf(a)*3.15f),
                         0.52f*s,(0.95f+0.18f*(i%3))*s,0.52f*s,i%2?g.accent:GOLD); }
        }
        // Piume/cristalli elmo extra per Leggendario/Mitico
        if(has(2)&&rarityTier>=4) for(int side=-1;side<=1;side+=2) for(int i=0;i<3;i++)
            DrawCube(P(side*(2.15f+i*0.62f),9.35f+i*0.72f,-0.55f-i*0.3f),
                     0.46f*s,1.25f*s,0.4f*s,i%2?WHITE:g.accent);
    }
    // --- MICRO-DETTAGLIO 1/16-1/32 reference finale Leonardo ---
    // Capelli/ciuffi, viso, mantello segmentato, trim armature, rivetti, cuciture.
    {
        Color hair = hero==0?Color{28,30,48,255}:hero==1?Color{74,46,30,255}:hero==2?Color{226,214,190,255}:Color{92,52,150,255};
        Color cape = hero==0?Color{196,42,54,255}:hero==1?Color{58,112,58,255}:hero==2?Color{206,58,54,255}:Color{92,48,150,255};
        Color trim = hero==2?GOLD:h.accent;
        if(ghost){ int v=((gearOverride%11)+11)%11;
            hair = v==1?Color{112,66,36,255}:v==2||v==4?Color{226,220,205,255}:v==5?Color{150,92,54,255}:Color{62,42,30,255};
            cape = v==0?Color{74,116,170,255}:v==1?Color{82,110,190,255}:v==6?Color{245,245,240,255}:v==7?Color{96,62,150,255}:v==8?Color{90,140,200,255}:Color{128,92,62,255};
            trim = v==7?GOLD:Color{245,225,180,255};
        }
        // Glow incanto/potenziamento arma: cubetti luminosi crescenti
        if(!ghost&&(gGame.enchant>0||gGame.weaponUpgrade>0)){
            int gl=std::min(6,gGame.enchant+gGame.weaponUpgrade);
            for(int i=0;i<gl;i++){ float a=gGame.time*3.2f+i*6.28318f/gl;
                DrawCube(P(3.85f+cosf(a)*0.85f,5.6f+i*0.55f,(attacking?2.35f:0.55f)+sinf(a)*0.85f),
                         0.42f*s,0.42f*s,0.42f*s,i%2?Color{255,214,110,255}:g.accent); } }
        auto micro=[&](float side,float up,float fwd,float sx,float sy,float sz,Color c){
            DrawCube(P(side,up,fwd),sx*s,sy*s,sz*s,c); };
        // Mantello a strisce fluide dietro (non un blocco unico)
        for(int i=-2;i<=2;i++){
            float sway=sinf(walkPhase*0.7f+i)*0.22f;
            micro(i*0.82f,4.15f,-1.92f+sway*0.25f,0.72f,4.9f-fabsf(i)*0.45f,0.22f,i%2?cape:Color{(unsigned char)(cape.r*0.72f),(unsigned char)(cape.g*0.72f),(unsigned char)(cape.b*0.72f),255});
            micro(i*0.82f,1.82f-fabsf(i)*0.2f,-2.02f+sway*0.35f,0.58f,0.5f,0.2f,trim);
        }
        // Capelli: frangia a ciocche 1/32, lati, nuca; cappuccio Nyx/NPC viola
        bool hood = (!ghost&&hero==3) || (ghost&&(((gearOverride%11)+11)%11)==10);
        if(hood){
            for(int i=-3;i<=3;i++) micro(i*0.52f,8.95f-fabsf(i)*0.12f,1.05f,0.5f,1.15f,0.55f,cape);
            for(int side=-1;side<=1;side+=2) for(int i=0;i<4;i++)
                micro(side*1.72f,8.35f-i*0.62f,0.72f-i*0.18f,0.42f,0.68f,0.62f,i%2?cape:hair);
            micro(0,9.72f,-0.35f,2.5f,0.75f,2.4f,cape);
            micro(0,10.25f,-0.75f,1.35f,0.55f,1.45f,trim);
        } else {
            for(int i=-3;i<=3;i++){
                float len=0.85f+((i+4)%3)*0.28f;
                micro(i*0.48f,8.72f-len*0.28f,1.48f,0.46f,len,0.34f,i%2?hair:Color{(unsigned char)std::min(255,hair.r+34),(unsigned char)std::min(255,hair.g+26),(unsigned char)std::min(255,hair.b+22),255});
            }
            for(int side=-1;side<=1;side+=2) for(int i=0;i<3;i++)
                micro(side*1.68f,8.15f-i*0.58f,0.95f-i*0.35f,0.38f,0.72f,0.55f,hair);
            micro(0,9.18f,-0.25f,3.35f,0.62f,3.15f,hair);
            if(hero==1&&!ghost) for(int i=0;i<5;i++) micro(1.55f,7.65f-i*0.62f,-0.95f-i*0.12f,0.55f,0.68f,0.55f,i%2?hair:trim); // treccia Sylva
        }
        // Viso micro: occhi con riflesso, sopracciglia, naso, bocca, guance
        for(int side=-1;side<=1;side+=2){
            micro(side*0.8f,7.42f,1.66f,0.52f,0.16f,0.12f,hair);
            micro(side*0.68f,7.38f,1.72f,0.16f,0.16f,0.08f,WHITE);
            micro(side*1.18f,6.82f,1.58f,0.42f,0.24f,0.12f,Color{244,150,140,255});
        }
        micro(0,7.02f,1.66f,0.24f,0.42f,0.16f,Color{214,150,112,255});
        micro(0,6.58f,1.62f,0.58f,0.14f,0.12f,Color{150,76,72,255});
        // Armatura/abito: bordi, rivetti 1/32, cuciture, tassets, cintura fibbie
        for(int i=-3;i<=3;i++){
            micro(i*0.58f,6.02f,1.58f,0.34f,0.3f,0.18f,trim);
            micro(i*0.58f,3.28f,1.58f,0.3f,0.42f,0.18f,i%2?trim:GOLD);
        }
        for(int side=-1;side<=1;side+=2){
            for(int i=0;i<3;i++) micro(side*(1.25f+i*0.55f),2.62f-i*0.18f,1.42f,0.48f,0.95f,0.24f,i%2?g.secondary:g.primary);
            for(int i=0;i<4;i++) micro(side*2.92f,4.85f-i*0.62f,0.78f,0.62f,0.34f,0.3f,i%2?trim:g.secondary); // bracciali
            for(int i=0;i<3;i++) micro(side*1.1f,1.15f+i*0.72f,(side<0?leg:-leg)+1.02f,1.15f,0.26f,0.22f,trim); // ginocchiere/stivali
        }
        micro(0,5.15f,1.86f,0.42f,0.72f,0.16f,WHITE);
        micro(0,4.62f,1.88f,0.72f,0.34f,0.16f,trim);
        if(ghost){ int v=((gearOverride%11)+11)%11;
            // NPC/villager reference: cappello paglia, grembiule, barba, chef, mago, mercante
            if(v==0){ micro(0,9.05f,0,4.5f,0.32f,4.5f,Color{232,190,92,255}); micro(0,9.55f,0,2.4f,0.8f,2.4f,Color{214,164,70,255});
                micro(3.65f,4.8f,0.7f,0.28f,5.6f,0.28f,Color{130,92,56,255});
                for(int i=-1;i<=1;i++) micro(3.65f+i*0.42f,8.05f,0.7f,0.2f,1.25f,0.2f,Color{190,196,205,255}); }
            else if(v==1){ for(int i=0;i<6;i++) micro(-1.45f,7.8f-i*0.58f,-0.9f,0.62f,0.66f,0.62f,hair);
                micro(0,3.65f,1.62f,2.5f,2.7f,0.24f,WHITE); }
            else if(v==2||v==4||v==5){ for(int i=-2;i<=2;i++) micro(i*0.48f,6.25f-fabsf(i)*0.22f,1.48f,0.46f,1.55f-fabsf(i)*0.28f,0.42f,hair); }
            else if(v==6){ micro(0,9.35f,0,2.9f,1.15f,2.9f,WHITE); micro(0,10.15f,0,2.25f,0.75f,2.25f,WHITE);
                micro(0,4.35f,1.66f,2.7f,3.1f,0.24f,WHITE); }
            else if(v==7){ micro(0,9.35f,-0.2f,4.4f,0.38f,4.4f,cape); micro(0,10.35f,-0.55f,2.2f,1.7f,2.2f,cape);
                micro(3.7f,5.0f,0.7f,0.3f,6.0f,0.3f,Color{130,92,56,255}); micro(3.7f,8.45f,0.7f,0.85f,0.85f,0.85f,GOLD); }
            else if(v==8){ micro(0,9.25f,0,3.5f,0.75f,3.5f,cape); micro(0,9.9f,0,2.3f,0.65f,2.3f,trim); }
            else if(v==9){ micro(0,4.1f,1.7f,2.9f,3.4f,0.26f,Color{150,104,66,255});
                for(int i=-1;i<=1;i++) micro(i*0.85f,4.5f,1.92f,0.55f,0.55f,0.16f,i==0?GOLD:trim); }
        }
    }
    (void)box;
}
static void drawEnemy(const Enemy&e,float time){
    // Solo scheletri: classe = arma/ruolo, variante = dungeon corrente.
    // 0 guerriero, 1 arciere, 2 mago, 3 corridore, 4 bruto. Elite piu' grande con corona.
    int cls=((e.type%5)+5)%5;
    float s=(e.elite?0.015f:0.011f)*(cls==4?1.22f:1.0f);
    Vector3 b=e.pos; b.y+=fabsf(sinf(time*5+e.phase))*0.004f;
    Color bone, dark, accent, glow;
    switch(gGame.currentKind){
        case 1: bone={226,232,205,255}; dark={92,70,44,255}; accent={86,150,66,255}; glow={150,255,120,255}; break; // forestale muschio/legno
        case 2: bone={232,218,200,255}; dark={86,82,88,255}; accent={196,92,44,255}; glow={255,150,60,255}; break;  // montano roccia/fuoco
        case 3: bone={226,214,240,255}; dark={52,36,92,255}; accent={140,84,220,255}; glow={210,140,255,255}; break; // void viola
        case 4: bone={238,226,196,255}; dark={120,92,54,255}; accent={214,170,84,255}; glow={110,230,220,255}; break; // Tempo sabbia/orologio
        default:bone={232,240,244,255}; dark={54,78,96,255}; accent={92,205,235,255}; glow={140,240,255,255}; break; // sotterraneo cristallo
    }
    if(e.flash>0){bone={255,250,235,255};dark={255,210,160,255};accent=WHITE;} // hit-flash leggibile
    float swing=sinf(time*5+e.phase)*0.7f;
    // Gambe ossute animate
    voxBox(b,-1.0f*s,1.35f*s, swing*s,1.15f*s,2.7f*s,1.15f*s,bone);
    voxBox(b, 1.0f*s,1.35f*s,-swing*s,1.15f*s,2.7f*s,1.15f*s,bone);
    voxBox(b,-1.0f*s,0.25f*s, swing*s+0.5f*s,1.5f*s,0.5f*s,2.0f*s,dark);
    voxBox(b, 1.0f*s,0.25f*s,-swing*s+0.5f*s,1.5f*s,0.5f*s,2.0f*s,dark);
    // Bacino, colonna e costole aperte (lettura scheletro immediata)
    voxBox(b,0,2.85f*s,0,3.2f*s,0.9f*s,1.8f*s,bone);
    voxBox(b,0,4.15f*s,-0.55f*s,0.85f*s,2.8f*s,0.85f*s,bone);
    for(int i=0;i<3;i++){ float y=(3.65f+i*0.82f)*s; float w=(3.9f-i*0.35f)*s;
        voxBox(b,0,y,0.55f*s,w,0.42f*s,0.55f*s,bone);
        voxBox(b,-w*0.5f,y,0,0.45f*s,0.42f*s,1.7f*s,bone);
        voxBox(b, w*0.5f,y,0,0.45f*s,0.42f*s,1.7f*s,bone); }
    voxBox(b,0,4.35f*s,0.95f*s,1.05f*s,1.05f*s,0.45f*s,glow); // nucleo variante
    // Spalle/armatura variante
    voxBox(b,-2.45f*s,5.65f*s,0,1.7f*s,1.15f*s,2.0f*s,dark);
    voxBox(b, 2.45f*s,5.65f*s,0,1.7f*s,1.15f*s,2.0f*s,dark);
    voxBox(b,-2.45f*s,6.35f*s,0,1.25f*s,0.45f*s,1.5f*s,accent);
    voxBox(b, 2.45f*s,6.35f*s,0,1.25f*s,0.45f*s,1.5f*s,accent);
    // Braccia ossute
    voxBox(b,-2.75f*s,4.15f*s,-swing*0.55f*s,0.95f*s,3.0f*s,0.95f*s,bone);
    voxBox(b, 2.75f*s,4.15f*s, swing*0.55f*s,0.95f*s,3.0f*s,0.95f*s,bone);
    // Teschio: cranio, mascella, denti, occhi luminosi variante
    voxBox(b,0,7.35f*s,0,3.15f*s,2.75f*s,3.0f*s,bone);
    voxBox(b,0,5.95f*s,0.35f*s,2.15f*s,0.75f*s,2.25f*s,bone);
    for(int i=-1;i<=1;i++)voxBox(b,i*0.72f*s,6.28f*s,1.55f*s,0.42f*s,0.62f*s,0.25f*s,WHITE);
    voxBox(b,-0.82f*s,7.55f*s,1.55f*s,0.72f*s,0.72f*s,0.28f*s,Color{24,18,30,255});
    voxBox(b, 0.82f*s,7.55f*s,1.55f*s,0.72f*s,0.72f*s,0.28f*s,Color{24,18,30,255});
    voxBox(b,-0.82f*s,7.55f*s,1.72f*s,0.34f*s,0.34f*s,0.18f*s,glow);
    voxBox(b, 0.82f*s,7.55f*s,1.72f*s,0.34f*s,0.34f*s,0.18f*s,glow);
    voxBox(b,0,6.95f*s,1.58f*s,0.45f*s,0.65f*s,0.25f*s,Color{24,18,30,255});
    // Decorazioni variante dungeon
    if(gGame.currentKind==0){ // cristalli su spalle/testa
        voxBox(b,-2.5f*s,7.15f*s,-0.4f*s,0.75f*s,1.7f*s,0.75f*s,accent);
        voxBox(b, 2.5f*s,7.0f*s,-0.4f*s,0.65f*s,1.35f*s,0.65f*s,glow);
        voxBox(b,0,9.15f*s,-0.5f*s,0.8f*s,1.5f*s,0.8f*s,accent);
    }else if(gGame.currentKind==1){ // muschio, foglie, rami
        voxBox(b,-1.15f*s,8.95f*s,0,1.7f*s,0.65f*s,2.2f*s,accent);
        voxBox(b,1.35f*s,8.75f*s,0.4f*s,1.25f*s,0.55f*s,1.6f*s,Color{62,120,52,255});
        voxBox(b,-3.25f*s,6.7f*s,0,0.45f*s,1.8f*s,0.45f*s,dark);
        voxBox(b,3.25f*s,6.55f*s,0,0.45f*s,1.5f*s,0.45f*s,dark);
        voxBox(b,0,3.15f*s,1.05f*s,2.5f*s,0.5f*s,0.4f*s,accent);
    }else if(gGame.currentKind==2){ // placche roccia e crepe fuoco
        voxBox(b,0,8.95f*s,0,3.5f*s,0.75f*s,3.3f*s,dark);
        voxBox(b,-1.55f*s,9.45f*s,0,0.8f*s,0.8f*s,2.4f*s,Color{112,108,116,255});
        voxBox(b,1.55f*s,9.45f*s,0,0.8f*s,0.8f*s,2.4f*s,Color{112,108,116,255});
        voxBox(b,0,4.35f*s,1.25f*s,0.5f*s,1.7f*s,0.3f*s,glow);
        voxBox(b,-2.45f*s,5.65f*s,1.05f*s,1.15f*s,0.45f*s,0.3f*s,glow);
        voxBox(b,2.45f*s,5.65f*s,1.05f*s,1.15f*s,0.45f*s,0.3f*s,glow);
    }else if(gGame.currentKind==3){ // corna void e mantello viola
        voxBox(b,-1.75f*s,9.25f*s,0,0.65f*s,1.9f*s,0.65f*s,accent);
        voxBox(b,1.75f*s,9.25f*s,0,0.65f*s,1.9f*s,0.65f*s,accent);
        voxBox(b,0,4.1f*s,-1.25f*s,4.1f*s,4.6f*s,0.55f*s,dark);
        voxBox(b,0,8.85f*s,-0.6f*s,2.4f*s,0.7f*s,2.2f*s,dark);
    }else{ // Tempo: clessidra/orologio sul petto, ingranaggi spalle
        voxBox(b,0,4.35f*s,1.28f*s,1.55f*s,1.55f*s,0.35f*s,accent);
        voxBox(b,0,4.35f*s,1.52f*s,0.95f*s,0.95f*s,0.22f*s,Color{255,248,220,255});
        voxBox(b,0,4.65f*s,1.68f*s,0.22f*s,0.65f*s,0.16f*s,dark);
        voxBox(b,0.28f*s,4.35f*s,1.68f*s,0.58f*s,0.22f*s,0.16f*s,dark);
        voxBox(b,-2.45f*s,6.85f*s,0,1.35f*s,1.35f*s,0.45f*s,accent);
        voxBox(b,2.45f*s,6.85f*s,0,1.35f*s,1.35f*s,0.45f*s,accent);
        voxBox(b,0,9.0f*s,0,2.6f*s,0.6f*s,2.6f*s,dark);
    }
    // Classe: arma/ruolo leggibile
    if(cls==0){ // guerriero spada+scudo
        voxBox(b,3.65f*s,5.2f*s,0.8f*s,0.55f*s,4.6f*s,0.55f*s,Color{205,214,224,255});
        voxBox(b,3.65f*s,7.75f*s,0.8f*s,0.85f*s,0.9f*s,0.4f*s,WHITE);
        voxBox(b,-3.75f*s,4.35f*s,0.75f*s,0.55f*s,4.0f*s,2.9f*s,dark);
        voxBox(b,-4.08f*s,4.5f*s,0.75f*s,0.32f*s,2.5f*s,1.7f*s,accent);
    }else if(cls==1){ // arciere arco+faretra
        for(int i=0;i<5;i++){ float yy=(3.2f+i*1.05f)*s; float zz=(0.9f-fabsf(i-2)*0.42f)*s;
            voxBox(b,3.85f*s,yy,zz,0.42f*s,1.05f*s,0.42f*s,dark); }
        voxBox(b,3.85f*s,5.3f*s,-0.15f*s,0.18f*s,4.3f*s,0.18f*s,WHITE);
        voxBox(b,-2.2f*s,5.0f*s,-1.25f*s,1.0f*s,3.2f*s,0.8f*s,dark);
        voxBox(b,-2.2f*s,6.9f*s,-1.25f*s,0.35f*s,0.9f*s,0.35f*s,accent);
    }else if(cls==2){ // mago cappuccio+bastone
        voxBox(b,0,8.95f*s,-0.25f*s,3.8f*s,0.85f*s,3.7f*s,dark);
        voxBox(b,0,9.85f*s,-0.65f*s,2.2f*s,1.25f*s,2.5f*s,dark);
        voxBox(b,3.75f*s,5.1f*s,0.55f*s,0.5f*s,5.6f*s,0.5f*s,dark);
        voxBox(b,3.75f*s,8.25f*s,0.55f*s,1.15f*s,1.15f*s,1.15f*s,glow);
    }else if(cls==3){ // corridore pugnali+cappuccio leggero
        voxBox(b,0,8.9f*s,-0.45f*s,3.55f*s,0.7f*s,3.35f*s,dark);
        voxBox(b,-3.55f*s,3.15f*s,0.95f*s,0.42f*s,2.3f*s,0.42f*s,Color{205,214,224,255});
        voxBox(b,3.55f*s,3.15f*s,0.95f*s,0.42f*s,2.3f*s,0.42f*s,Color{205,214,224,255});
        voxBox(b,0,2.95f*s,1.0f*s,2.7f*s,0.55f*s,0.4f*s,accent);
    }else{ // bruto martello+corazza pesante
        voxBox(b,0,4.35f*s,0.95f*s,4.3f*s,3.1f*s,0.65f*s,dark);
        voxBox(b,0,4.35f*s,1.35f*s,2.2f*s,1.7f*s,0.35f*s,accent);
        voxBox(b,4.15f*s,5.6f*s,0.55f*s,0.7f*s,5.4f*s,0.7f*s,dark);
        voxBox(b,4.15f*s,8.55f*s,0.55f*s,3.1f*s,1.9f*s,1.9f*s,Color{112,108,116,255});
        voxBox(b,4.15f*s,8.55f*s,1.58f*s,2.0f*s,0.8f*s,0.3f*s,glow);
    }
    if(e.elite){ // elite separato: corona oro + gemma
        for(int i=-1;i<=1;i++)voxBox(b,i*1.05f*s,9.55f*s,0,0.62f*s,1.15f*s,0.62f*s,GOLD);
        voxBox(b,0,9.05f*s,0,3.15f*s,0.55f*s,3.0f*s,GOLD);
        voxBox(b,0,9.15f*s,1.58f*s,0.75f*s,0.75f*s,0.3f*s,glow);
    }

    // Micro-dettaglio scheletro 1/16-1/32: vertebre, dita, crepe, denti, strappi
    for(int i=0;i<5;i++) voxBox(b,0,(3.25f+i*0.52f)*s,-0.95f*s,0.62f*s,0.34f*s,0.42f*s,i%2?WHITE:bone);
    for(int side=-1;side<=1;side+=2){
        for(int i=0;i<4;i++) voxBox(b,side*2.75f*s,(2.45f-i*0.28f)*s,(0.55f+i*0.12f)*s,0.24f*s,0.42f*s,0.24f*s,bone); // dita
        for(int i=0;i<3;i++) voxBox(b,side*(0.72f+i*0.42f)*s,0.18f*s,(1.35f+(side<0?swing:-swing))*s,0.26f*s,0.28f*s,0.72f*s,bone); // piedi
        voxBox(b,side*1.18f*s,8.28f*s,1.48f*s,0.55f*s,0.18f*s,0.18f*s,dark); // crepe cranio
        voxBox(b,side*0.42f*s,6.05f*s,1.72f*s,0.2f*s,0.48f*s,0.14f*s,WHITE);
    }
    for(int i=-2;i<=2;i++) voxBox(b,i*0.5f*s,5.72f*s,1.42f*s,0.28f*s,0.42f*s,0.18f*s,i%2?bone:WHITE);
    if(cls==2||gGame.currentKind==3) for(int i=-2;i<=2;i++)
        voxBox(b,i*0.78f*s,(3.55f-fabsf(i)*0.35f)*s,-1.62f*s,0.62f*s,3.6f*s-fabsf(i)*0.55f*s,0.2f*s,i%2?dark:accent); // mantello strappato
    for(int i=0;i<4;i++) voxBox(b,(-1.35f+i*0.9f)*s,5.95f*s,1.08f*s,0.3f*s,0.3f*s,0.18f*s,accent); // rivetti
    float f=std::clamp(e.hp/e.maxHp,0.0f,1.0f);
    voxBox(b,0,10.35f*s,0,4.4f*s,.35f*s,.2f*s,Color{30,20,28,220});
    voxBox(b,-(1-f)*2.2f*s,10.40f*s,.12f*s,4.4f*s*f,.3f*s,.22f*s,Color{235,70,60,255});
}
static void drawBoss(float time){
    if(!gGame.boss.active||!gGame.boss.alive)return; BossState&b=gGame.boss;
    const BossDef&bd=BOSS_DEFS[b.defIdx];
    float s=0.034f*b.scale; Vector3 p=b.pos; p.y+=sinf(time*1.6f)*0.014f;
    if(b.telegraph>0){ float r=(b.pattern==0?0.46f:(b.pattern==5?0.55f:0.72f))*b.scale;
        float frac=1.0f-std::clamp(b.telegraph/0.85f,0.0f,1.0f); // si riempie verso l'impatto
        for(int i=0;i<4;i++)DrawCircle3D(Vector3{p.x,CUBE_SIZE*(1.15f+i*0.08f),p.z},r*(0.35f+0.22f*i),Vector3{1,0,0},90,i%2?bd.glow:Color{255,60,50,255});
        DrawCircle3D(Vector3{p.x,CUBE_SIZE*1.55f,p.z},r*frac,Vector3{1,0,0},90,WHITE);
        for(int i=0;i<8;i++){float a=i*0.785398f+time*2.2f;
            DrawCube(Vector3{p.x+cosf(a)*r,CUBE_SIZE*1.5f,p.z+sinf(a)*r},0.018f,0.05f+0.04f*frac,0.018f,bd.glow);} }
    Color main=bd.main, acc=bd.accent, glow=bd.glow;
    Color dark=Color{(unsigned char)(main.r*0.45f),(unsigned char)(main.g*0.45f),(unsigned char)(main.b*0.55f),255};
    float flap=sinf(time*(b.phase==2?4.2f:2.2f))*0.55f;
    auto wing=[&](int side,float baseY,float len,float drop,Color c1,Color c2){
        for(int i=0;i<7;i++){ float xx=side*(4.2f+i*len/7.0f);
            float yy=baseY-i*drop+flap*(1.0f+i*0.16f);
            voxBox(p,xx*s,yy*s,-1.65f*s,3.4f*s,(7.2f-i*0.82f)*s,.58f*s,i%2?c2:c1);
            voxBox(p,xx*s,(yy-3.2f+i*0.32f)*s,-1.35f*s,2.4f*s,1.15f*s,.5f*s,acc); } };
    auto eyeRing=[&](float cx,float cy,float cz,float radius,float tilt,Color ring){
        int n=22;
        for(int i=0;i<n;i++){float a=i*6.28318f/n+time*0.35f;
            float x=cx+cosf(a)*radius, y=cy+sinf(a)*radius*cosf(tilt), z=cz+sinf(a)*radius*sinf(tilt);
            voxBox(p,x*s,y*s,z*s,1.05f*s,1.05f*s,1.05f*s,ring);
            if(i%3==0){voxBox(p,x*s,y*s,(z+0.75f)*s,.62f*s,.62f*s,.35f*s,WHITE);
                       voxBox(p,x*s,y*s,(z+1.05f)*s,.34f*s,.34f*s,.25f*s,Color{255,50,50,255});}} };
    auto halo=[&](float y,float radius,bool broken){
        int n=18; for(int i=0;i<n;i++){ if(broken&&i>12&&i<16)continue;
            float a=i*6.28318f/n+time*0.5f;
            voxBox(p,cosf(a)*radius*s,(y+sinf(a)*0.35f)*s,sinf(a)*radius*s,.85f*s,.55f*s,.85f*s,GOLD);} };
    // Corpo base imponente (scala ~4x player, tier alti ancora piu' grandi)
    if(b.type==5){ // ancestrale Evangelion: gambe/braccia lunghissime, torso snello
        voxBox(p,-1.55f*s,2.7f*s,0,1.65f*s,5.8f*s,1.9f*s,main);voxBox(p,1.55f*s,2.7f*s,0,1.65f*s,5.8f*s,1.9f*s,main);
        voxBox(p,-1.55f*s,0.35f*s,0.8f*s,2.2f*s,.8f*s,3.4f*s,dark);voxBox(p,1.55f*s,0.35f*s,0.8f*s,2.2f*s,.8f*s,3.4f*s,dark);
        voxBox(p,0,7.15f*s,0,5.2f*s,4.6f*s,3.4f*s,main);
        voxBox(p,-3.9f*s,6.2f*s,0,1.55f*s,7.6f*s,1.55f*s,main);voxBox(p,3.9f*s,6.2f*s,0,1.55f*s,7.6f*s,1.55f*s,main);
        voxBox(p,-3.9f*s,2.15f*s,.5f*s,2.0f*s,2.4f*s,2.0f*s,dark);voxBox(p,3.9f*s,2.15f*s,.5f*s,2.0f*s,2.4f*s,2.0f*s,dark);
        for(int i=-1;i<=1;i++){voxBox(p,-3.9f*s+i*.65f*s,0.75f*s,.9f*s,.42f*s,1.5f*s,.42f*s,WHITE);
                               voxBox(p,3.9f*s+i*.65f*s,0.75f*s,.9f*s,.42f*s,1.5f*s,.42f*s,WHITE);}
        // Nucleo rosso pulsante + costole
        float pulse=1.25f+sinf(time*5)*0.18f+(b.phase==2?0.35f:0);
        voxBox(p,0,7.35f*s,1.9f*s,pulse*s,pulse*s,.65f*s,Color{255,45,45,255});
        voxBox(p,0,7.35f*s,2.3f*s,.65f*s,.65f*s,.4f*s,WHITE);
        for(int i=0;i<3;i++){voxBox(p,-2.15f*s,(6.25f+i*1.05f)*s,1.72f*s,1.7f*s,.5f*s,.45f*s,WHITE);
                             voxBox(p,2.15f*s,(6.25f+i*1.05f)*s,1.72f*s,1.7f*s,.5f*s,.45f*s,WHITE);}
        // Maschera allungata ancestrale
        voxBox(p,0,11.15f*s,0,3.35f*s,4.9f*s,3.5f*s,Color{244,238,228,255});
        voxBox(p,0,9.55f*s,1.72f*s,2.15f*s,1.5f*s,.5f*s,dark);
        for(int i=-2;i<=2;i++)voxBox(p,i*.62f*s,9.55f*s,2.02f*s,.34f*s,1.05f*s,.28f*s,WHITE);
        voxBox(p,-1.0f*s,11.85f*s,1.82f*s,.72f*s,.72f*s,.35f*s,Color{255,45,45,255});
        voxBox(p,1.0f*s,11.85f*s,1.82f*s,.72f*s,.72f*s,.35f*s,Color{255,45,45,255});
        voxBox(p,0,13.15f*s,1.55f*s,.55f*s,1.15f*s,.4f*s,acc);
        wing(-1,10.8f,10.5f,0.72f,glow,WHITE); wing(1,10.8f,10.5f,0.72f,glow,WHITE);
        eyeRing(0,15.2f,-1.2f,4.6f,0.45f,GOLD);
    } else if(b.type==3){ // Ofanim: ruote concentriche piene di occhi, nucleo centrale
        eyeRing(0,7.6f,-0.6f,6.4f,0.18f,acc);
        eyeRing(0,7.6f,0.4f,4.7f,1.05f,GOLD);
        eyeRing(0,7.6f,-1.4f,3.1f,-0.75f,main);
        voxBox(p,0,7.6f*s,0.9f*s,3.6f*s,3.6f*s,2.6f*s,main);
        voxBox(p,0,7.6f*s,2.35f*s,1.7f*s,1.7f*s,.6f*s,WHITE);
        voxBox(p,0,7.6f*s,2.75f*s,.85f*s,.85f*s,.45f*s,Color{255,45,45,255});
        wing(-1,11.6f,8.5f,0.85f,main,glow); wing(1,11.6f,8.5f,0.85f,main,glow);
        for(int side=-1;side<=1;side+=2){voxBox(p,side*2.3f*s,2.5f*s,0,1.5f*s,5.2f*s,1.5f*s,dark);
            voxBox(p,side*2.3f*s,0.35f*s,.7f*s,2.2f*s,.8f*s,3.0f*s,acc);}
        halo(14.6f,3.4f,false);
    } else if(b.type==4){ // Serafino: sei ali, volto coperto, aureola
        voxBox(p,-1.4f*s,2*s,0,2.2f*s,4.5f*s,2.4f*s,main);voxBox(p,1.4f*s,2*s,0,2.2f*s,4.5f*s,2.4f*s,main);
        voxBox(p,0,6.2f*s,0,6.2f*s,5.6f*s,3.9f*s,main);voxBox(p,0,6.4f*s,2.1f*s,3.4f*s,3.4f*s,.6f*s,acc);
        voxBox(p,0,6.4f*s,2.55f*s,1.35f*s,1.35f*s,.5f*s,glow);
        voxBox(p,-4.3f*s,6.4f*s,0,2.0f*s,5.8f*s,2.0f*s,main);voxBox(p,4.3f*s,6.4f*s,0,2.0f*s,5.8f*s,2.0f*s,main);
        voxBox(p,0,10.25f*s,0,4.1f*s,3.9f*s,3.9f*s,Color{244,238,228,255});
        wing(-1,12.4f,10.0f,0.62f,WHITE,glow); wing(1,12.4f,10.0f,0.62f,WHITE,glow);
        wing(-1,9.4f,8.6f,0.95f,glow,main);   wing(1,9.4f,8.6f,0.95f,glow,main);
        // ali basse che coprono i piedi
        for(int side=-1;side<=1;side+=2)for(int i=0;i<4;i++)
            voxBox(p,side*(2.8f+i*1.35f)*s,(3.4f-i*.55f+flap*.3f)*s,1.15f*s,2.5f*s,3.4f*s,.55f*s,i%2?glow:WHITE);
        halo(13.4f,3.0f,false);
        voxBox(p,5.9f*s,7.2f*s,1*s,.85f*s,10.5f*s,.85f*s,acc);
        voxBox(p,5.9f*s,12.9f*s,1*s,1.55f*s,2.1f*s,.6f*s,WHITE);
    } else { // angelo caduto / guardiano / drago, palette dal BossDef
        voxBox(p,-1.4f*s,2*s,0,2.2f*s,4.5f*s,2.4f*s,main);voxBox(p,1.4f*s,2*s,0,2.2f*s,4.5f*s,2.4f*s,main);
        voxBox(p,0,6.2f*s,0,6.5f*s,5.5f*s,4*s,main);voxBox(p,0,6.4f*s,2.15f*s,3.5f*s,3.5f*s,.6f*s,acc);
        voxBox(p,0,6.4f*s,2.6f*s,1.4f*s,1.4f*s,.5f*s,glow);
        voxBox(p,-4.4f*s,6.5f*s,0,2.2f*s,6*s,2.2f*s,main);voxBox(p,4.4f*s,6.5f*s,0,2.2f*s,6*s,2.2f*s,main);
        voxBox(p,0,10.3f*s,0,4.4f*s,4*s,4.2f*s,b.type==0?Color{238,196,164,255}:main);
        voxBox(p,-1.1f*s,10.5f*s,2.2f*s,.7f*s,.7f*s,.3f*s,Color{255,50,50,255});
        voxBox(p,1.1f*s,10.5f*s,2.2f*s,.7f*s,.7f*s,.3f*s,Color{255,50,50,255});
        if(b.type==0){ wing(-1,11.2f,10.5f,0.78f,WHITE,Color{250,205,200,255});
            wing(1,11.2f,10.5f,0.78f,WHITE,Color{250,205,200,255});
            halo(13.3f,2.7f,true);
            voxBox(p,5.8f*s,7*s,1*s,.9f*s,10.5f*s,.9f*s,acc);voxBox(p,5.8f*s,12.7f*s,1*s,1.6f*s,2.1f*s,.6f*s,WHITE);
            for(int side=-1;side<=1;side+=2)for(int i=0;i<3;i++)
                voxBox(p,side*4.4f*s,(4.1f-i*.8f)*s,1.25f*s,1.5f*s,.45f*s,.45f*s,dark); // catene
        }else if(b.type==1){ voxBox(p,-4.8f*s,9.6f*s,0,3.6f*s,1.9f*s,3.6f*s,dark);voxBox(p,4.8f*s,9.6f*s,0,3.6f*s,1.9f*s,3.6f*s,dark);
            for(int side=-1;side<=1;side+=2){voxBox(p,side*4.8f*s,10.9f*s,0,1.25f*s,.8f*s,1.25f*s,acc);
                voxBox(p,side*6.15f*s,11.4f*s,0,.65f*s,1.8f*s,.65f*s,GOLD);
                voxBox(p,side*2.25f*s,12.55f*s,0,.7f*s,2.1f*s,.7f*s,acc);}
            voxBox(p,-6.3f*s,6*s,1.5f*s,.85f*s,8.4f*s,5.8f*s,dark);voxBox(p,-6.85f*s,6.4f*s,1.5f*s,.42f*s,4.2f*s,3.1f*s,acc);
            voxBox(p,-7.12f*s,6.4f*s,1.5f*s,.3f*s,1.6f*s,1.6f*s,glow);
            voxBox(p,6.3f*s,8*s,0,1.05f*s,9.4f*s,1.05f*s,Color{92,64,40,255});
            voxBox(p,6.3f*s,13.1f*s,0,4.8f*s,3.1f*s,3.1f*s,main);voxBox(p,6.3f*s,13.1f*s,1.65f*s,2.7f*s,1.1f*s,.35f*s,glow);
        }else{ wing(-1,10.8f,10.0f,0.85f,main,acc); wing(1,10.8f,10.0f,0.85f,main,acc);
            voxBox(p,0,13.1f*s,-.5f*s,1.25f*s,3.6f*s,1.25f*s,acc);
            voxBox(p,-2.45f*s,12.3f*s,0,.85f*s,2.7f*s,.85f*s,WHITE);voxBox(p,2.45f*s,12.3f*s,0,.85f*s,2.7f*s,.85f*s,WHITE);
            voxBox(p,0,9.15f*s,2.25f*s,2.7f*s,.75f*s,.5f*s,WHITE);
            for(int i=-1;i<=1;i++)voxBox(p,i*1.0f*s,8.55f*s,2.25f*s,.5f*s,.85f*s,.4f*s,WHITE);
            for(int i=1;i<7;i++)voxBox(p,sinf(time*2+i)*0.35f*s,(5.2f-i*.55f)*s,-(2.6f+i*1.55f)*s,(3.6f-i*.36f)*s,1.45f*s,1.9f*s,i==6?glow:main); }
    }

    // Micro-dettaglio boss 1/16-1/32: piume, filigrana, gemme, frammenti, robe
    for(int side=-1;side<=1;side+=2){
        for(int row=0;row<3;row++) for(int i=0;i<7;i++){
            float xx=side*(5.0f+i*1.55f), yy=11.9f-row*2.15f-i*0.62f+flap*(0.5f+i*0.14f);
            voxBox(p,xx*s,yy*s,-1.05f*s,1.15f*s,0.42f*s,0.34f*s,(i+row)%4==0?Color{255,226,160,255}:((i+row)%2?WHITE:Color{238,220,245,255}));
            voxBox(p,(xx+side*0.55f)*s,(yy-0.62f)*s,-0.92f*s,0.72f*s,0.3f*s,0.3f*s,(i%3==0?GOLD:Color{232,214,238,255}));
        }
        for(int i=0;i<5;i++) voxBox(p,side*(2.2f+i*0.55f)*s,(8.65f-i*0.72f)*s,2.18f*s,0.34f*s,0.58f*s,0.24f*s,i%3==0?GOLD:Color{240,226,248,255});
        for(int i=0;i<4;i++) voxBox(p,side*4.42f*s,(8.8f-i*1.05f)*s,1.28f*s,1.15f*s,0.42f*s,0.3f*s,i%2?Color{196,150,255,255}:GOLD);
    }
    for(int i=-3;i<=3;i++){
        voxBox(p,i*0.82f*s,(2.15f-fabsf(i)*0.28f)*s,1.72f*s,0.62f*s,3.9f*s-fabsf(i)*0.42f*s,0.28f*s,i%2?dark:main); // robe strips
        voxBox(p,i*0.82f*s,0.55f*s,1.82f*s,0.46f*s,0.42f*s,0.24f*s,GOLD);
        voxBox(p,i*1.05f*s,12.85f*s,1.55f*s,0.42f*s,0.72f*s,0.3f*s,i%2?glow:GOLD); // corona/filigrana
    }
    for(int i=0;i<14;i++){ float a=time*0.55f+i*0.449f;
        float rr=(9.5f+(i%4)*1.15f)*s;
        voxBox(p,cosf(a)*rr,(5.2f+(i%6)*1.25f+sinf(time*1.8f+i)*0.45f)*s,sinf(a)*rr,
               (0.42f+(i%3)*0.22f)*s,(0.72f+(i%4)*0.28f)*s,0.34f*s,i%3==0?GOLD:glow); }
    // Occhi fluttuanti + scintille ancestrali, enrage fase 2
    for(int i=0;i<6;i++){float a=time*0.9f+i*1.047f;
        float x=cosf(a)*(8.6f+b.phase)*s,z=sinf(a)*(8.6f+b.phase)*s,y=(8.6f+sinf(time*2+i)*1.4f)*s;
        voxBox(p,x,y,z,.85f*s,.85f*s,.85f*s,WHITE);
        voxBox(p,x,y,z+0.55f*s,.42f*s,.42f*s,.3f*s,b.phase==2?Color{255,45,45,255}:glow);}
    // Firma unica per boss: categoria (defIdx/5) + tier (defIdx%5)
    { int kind=b.defIdx/5, tier=b.defIdx%5;
      // Corona crescente col tier: punte = tier+2
      for(int i=0;i<tier+2;i++){ float x=(i-(tier+1)*0.5f)*1.15f;
          voxBox(p,x*s,14.1f*s,0.6f*s,0.62f*s,(1.1f+tier*0.28f)*s,0.62f*s,i%2?GOLD:glow); }
      if(kind==0){ // sotterraneo: cristalli sulle spalle/schiena
          for(int side=-1;side<=1;side+=2)for(int i=0;i<3+tier;i++)
              voxBox(p,side*(3.4f+i*0.8f)*s,(9.6f+i*0.9f)*s,-2.3f*s,0.8f*s,(2.2f+i*0.5f)*s,0.8f*s,i%2?glow:acc);
      } else if(kind==1){ // forestale: rami, foglie, fiori, radici
          for(int side=-1;side<=1;side+=2)for(int i=0;i<4;i++){
              voxBox(p,side*(2.6f+i*1.15f)*s,(12.6f+i*0.75f)*s,-0.8f*s,1.5f*s,0.55f*s,0.55f*s,Color{96,66,40,255});
              voxBox(p,side*(3.2f+i*1.15f)*s,(13.2f+i*0.75f)*s,-0.8f*s,1.15f*s,1.15f*s,1.15f*s,i%2?Color{86,160,74,255}:Color{240,160,190,255}); }
          for(int i=-2;i<=2;i++)voxBox(p,i*1.7f*s,0.5f*s,2.6f*s,0.7f*s,1.0f*s,0.7f*s,Color{96,66,40,255});
      } else if(kind==2){ // montano: corna roccia, braci, placche
          for(int side=-1;side<=1;side+=2)for(int i=0;i<4;i++)
              voxBox(p,side*(2.2f+i*0.95f)*s,(12.2f+i*0.85f)*s,0,0.85f*s,1.15f*s,0.85f*s,i==3?Color{255,130,44,255}:dark);
          for(int i=-2;i<=2;i++)voxBox(p,i*1.55f*s,4.6f*s,2.25f*s,1.15f*s,1.5f*s,0.4f*s,i%2?dark:acc);
      } else if(kind==3){ // void: frammenti orbitanti + occhi extra
          for(int i=0;i<8+tier*2;i++){ float a=time*1.15f+i*6.28318f/(8+tier*2);
              voxBox(p,cosf(a)*11.5f*s,(7.5f+sinf(time*2.2f+i)*2.2f)*s,sinf(a)*11.5f*s,0.9f*s,1.5f*s,0.5f*s,i%2?glow:acc); }
      } else { // Tempo: clessidra petto, ingranaggi, sabbia che cade
          voxBox(p,0,8.9f*s,2.45f*s,1.9f*s,0.55f*s,0.45f*s,GOLD);
          voxBox(p,0,6.1f*s,2.45f*s,1.9f*s,0.55f*s,0.45f*s,GOLD);
          voxBox(p,0,7.5f*s,2.45f*s,0.55f*s,2.6f*s,0.4f*s,Color{240,226,196,255});
          voxBox(p,0,6.75f*s,2.6f*s,1.15f*s,0.8f*s,0.35f*s,Color{214,170,84,255});
          for(int side=-1;side<=1;side+=2){ float a=time*(side>0?1.4f:-1.4f);
              for(int i=0;i<8;i++){ float aa=a+i*0.785f;
                  voxBox(p,(side*7.6f+cosf(aa)*1.9f)*s,(9.2f+sinf(aa)*1.9f)*s,-1.6f*s,0.72f*s,0.72f*s,0.5f*s,i%2?GOLD:acc); } }
      } }
    // Artefatto impugnato per categoria + monoliti glifo defIdx (25 firme)
    { int kind=b.defIdx/5, tier=b.defIdx%5;
      float hx=7.4f, hy=8.2f+sinf(time*2.1f)*0.45f;
      if(kind==0){ // cristallo-prisma fluttuante
          voxBox(p,hx*s,hy*s,1.6f*s,1.5f*s,2.6f*s,1.5f*s,glow);
          voxBox(p,hx*s,(hy+1.9f)*s,1.6f*s,0.8f*s,1.4f*s,0.8f*s,WHITE);
      } else if(kind==1){ // ramo vivo con foglie/fiori
          voxBox(p,hx*s,(hy-1.6f)*s,1.6f*s,0.65f*s,5.6f*s,0.65f*s,Color{96,66,40,255});
          for(int i=0;i<5;i++)voxBox(p,(hx+sinf(i*2.4f)*1.15f)*s,(hy+0.8f+i*0.72f)*s,1.6f*s,
              1.05f*s,1.05f*s,1.05f*s,i%2?Color{86,160,74,255}:Color{240,160,190,255});
      } else if(kind==2){ // martello/meteorite braci
          voxBox(p,hx*s,(hy-1.8f)*s,1.6f*s,0.8f*s,6.2f*s,0.8f*s,dark);
          voxBox(p,hx*s,(hy+2.2f)*s,1.6f*s,3.4f*s,2.5f*s,2.5f*s,Color{112,108,116,255});
          voxBox(p,hx*s,(hy+2.2f)*s,3.0f*s,1.7f*s,1.0f*s,0.4f*s,Color{255,130,44,255});
      } else if(kind==3){ // occhio void con anello
          voxBox(p,hx*s,hy*s,1.6f*s,2.0f*s,2.0f*s,1.2f*s,WHITE);
          voxBox(p,hx*s,hy*s,2.35f*s,0.95f*s,0.95f*s,0.5f*s,Color{255,45,45,255});
          for(int i=0;i<10;i++){float a=time*1.6f+i*0.628f;
              voxBox(p,(hx+cosf(a)*2.35f)*s,(hy+sinf(a)*2.35f)*s,1.6f*s,0.55f*s,0.55f*s,0.55f*s,i%2?GOLD:glow);}
      } else { // clessidra ancestrale
          voxBox(p,hx*s,(hy+1.9f)*s,1.6f*s,2.3f*s,0.55f*s,0.7f*s,GOLD);
          voxBox(p,hx*s,(hy-1.9f)*s,1.6f*s,2.3f*s,0.55f*s,0.7f*s,GOLD);
          voxBox(p,hx*s,hy*s,1.6f*s,0.65f*s,3.4f*s,0.55f*s,Color{240,226,196,255});
          voxBox(p,hx*s,(hy-1.15f)*s,1.85f*s,1.35f*s,0.95f*s,0.4f*s,Color{214,170,84,255});
      }
      // Monoliti orbitanti: 5 bit defIdx accesi = firma leggibile del boss
      for(int i=0;i<5;i++){ float a=time*0.42f+i*1.2566f;
          bool on=((b.defIdx+1)>>i)&1;
          float rr=13.2f+tier*0.55f;
          voxBox(p,cosf(a)*rr*s,(6.2f+sinf(time*1.4f+i)*1.5f)*s,sinf(a)*rr*s,
                 1.05f*s,(on?3.4f:1.7f)*s,0.62f*s,on?glow:dark);
          if(on)voxBox(p,cosf(a)*rr*s,(8.35f+sinf(time*1.4f+i)*1.5f)*s,sinf(a)*rr*s,
                       0.62f*s,0.62f*s,0.62f*s,WHITE); }
      // Anelli aura a terra: 1 + tier
      for(int ring=0;ring<=tier;ring++){
          float rr=(10.5f+ring*1.85f)*s;
          DrawCircle3D(Vector3{p.x,CUBE_SIZE*1.16f+ring*0.004f,p.z},rr,Vector3{1,0,0},90,
                       ring%2?acc:glow); }
    }
    if(b.phase==2){ voxBox(p,0,15.0f*s,0,1.7f*s,1.7f*s,1.7f*s,Color{255,60,50,255});
        eyeRing(0,8.2f,-2.6f,8.8f,0.25f,Color{255,70,60,255}); }
}
static void drawVillageLife(float time){
    if(!gDetailVillageSpotOk)return; float gx=gDetailVillageSpot.x*CUBE_SIZE,gz=gDetailVillageSpot.y*CUBE_SIZE;
    float gy=0; if(!groundHeightAtWorld(gx,gz,gy))return;
    float u=CUBE_SIZE; int stage=gGame.buildStage; int lvl=gGame.villageLevel;
    // Casa villaggio alto dettaglio (livello casa originale placeHut e oltre):
    // fondazione pietre singole, intonaco a pannelli, telaio legno a vista con
    // controventi, cantonali pietra, porta a assi con ferramenta, finestre
    // incassate con croce/fioriere/persiane, tetto tegola per tegola con
    // gronda/dormer/camino a corsi, portico, giardino/recinto/props.
    auto shade=[](Color c,float f){ return Color{(unsigned char)std::clamp((int)(c.r*f),0,255),
        (unsigned char)std::clamp((int)(c.g*f),0,255),(unsigned char)std::clamp((int)(c.b*f),0,255),c.a}; };
    auto groundAt=[&](float ox,float oz){ float y=gy;
        groundHeightAtWorld(gx+ox*u,gz+oz*u,y); return y; };
    // Layout organico: scala e orientamento diversi per casa, porte rivolte
    // verso sentieri/piazze irregolari invece di una griglia schematica.
    auto house=[&](float ox,float oz,int st,Color roof,Color wall,float sc=1.0f,float facing=1.0f,float mirror=1.0f){
        Vector3 base={gx+ox*u,groundAt(ox,oz),gz+oz*u};
        auto B=[&](float x,float y,float z,float sx,float sy,float sz,Color c){
            voxBox(base,mirror*x*sc*u,y*sc*u,facing*z*sc*u,sx*sc*u,sy*sc*u,sz*sc*u,c); };
        unsigned seed=(unsigned)(fabsf(ox)*131+fabsf(oz)*57+st*7);
        auto rnd=[&](int i){ return ((seed*2654435761u+(unsigned)i*40503u)>>13)%100/100.0f; };
        const Color wood{122,84,50,255},woodDark{92,60,36,255},woodLight{164,118,74,255};
        const Color stone{148,144,150,255},stoneDark{112,108,118,255},stoneLight{186,180,172,255};
        const Color iron{66,64,76,255},brass{206,164,74,255};
        const Color glow{255,205,116,255},glowCore{255,236,180,255},glowDeep{232,150,64,255};
        int wallH=std::clamp(2+st,2,9);
        // --- Fondazione: due corsi di pietre singole sfalsate + soglia ---
        for(int row=0;row<2;row++){
            float y=0.45f+row*0.85f;
            for(int i=0;i<8;i++){ float x=-7.4f+i*2.12f+(row?1.0f:0);
                Color c=rnd(i+row*20)<0.3f?stoneDark:(rnd(i+row*20)<0.6f?stone:stoneLight);
                B(x,y,6.05f,2.0f,0.8f,0.9f,c); B(x,y,-6.05f,2.0f,0.8f,0.9f,shade(c,0.92f)); }
            for(int i=0;i<6;i++){ float z=-5.2f+i*2.12f+(row?1.0f:0);
                Color c=rnd(i+40+row*20)<0.35f?stoneDark:stone;
                B(-8.05f,y,z,0.9f,0.8f,2.0f,c); B(8.05f,y,z,0.9f,0.8f,2.0f,shade(c,0.95f)); }
        }
        B(0,1.42f,6.1f,16.9f,0.35f,1.1f,stoneLight); B(0,1.42f,-6.1f,16.9f,0.35f,1.1f,stone);
        B(-8.1f,1.42f,0,1.1f,0.35f,12.9f,stone);   B(8.1f,1.42f,0,1.1f,0.35f,12.9f,stoneLight);
        // --- Muri: intonaco a pannelli con variazioni e macchie consumate ---
        for(int side=-1;side<=1;side+=2){
            for(int i=0;i<8;i++){ float x=-7+i*2;
                float f=0.94f+rnd(i+side*30)*0.10f;
                B(x,1.6f+wallH*0.5f,side*5.75f,1.96f,wallH,0.85f,shade(wall,f)); }
            for(int i=0;i<6;i++){ float z=-5+i*2;
                float f=0.92f+rnd(i+60+side*30)*0.10f;
                B(side*7.75f,1.6f+wallH*0.5f,z,0.85f,wallH,1.96f,shade(wall,f*0.97f)); }
            // macchie intonaco consumato (micro-pannelli a filo muro)
            for(int i=0;i<10;i++){ float x=-7+rnd(i+90+side*7)*14, y=2.2f+rnd(i+120+side*7)*std::max(1.0f,wallH-1.5f);
                B(x,y,side*6.22f,0.7f+rnd(i+150)*0.9f,0.55f+rnd(i+160)*0.7f,0.12f,shade(wall,0.84f)); }
        }
        // --- Telaio legno a vista: montanti, traverse, controventi ---
        for(int side=-1;side<=1;side+=2){
            for(int i=0;i<=4;i++){ float x=-8+i*4;
                B(x,1.6f+wallH*0.5f,side*6.18f,0.62f,wallH,0.42f,woodDark); }
            for(int i=0;i<=3;i++){ float z=-6+i*4;
                B(side*8.18f,1.6f+wallH*0.5f,z,0.42f,wallH,0.62f,woodDark); }
            B(0,1.85f,side*6.18f,16.6f,0.62f,0.42f,woodDark);
            B(0,1.6f+wallH-0.3f,side*6.18f,16.6f,0.66f,0.42f,woodDark);
            if(wallH>=6)B(0,5.9f,side*6.18f,16.6f,0.5f,0.4f,wood);
            B(side*8.18f,1.85f,0,0.42f,0.62f,12.6f,woodDark);
            B(side*8.18f,1.6f+wallH-0.3f,0,0.42f,0.66f,12.6f,woodDark);
            if(wallH>=6)B(side*8.18f,5.9f,0,0.4f,0.5f,12.6f,wood);
        }
        if(wallH>=7)for(int sx=-1;sx<=1;sx+=2)for(int i=0;i<6;i++){ // controventi diagonali a gradini
            B(sx*(7.3f-i*0.52f),8.9f-i*0.52f,6.24f,0.55f,0.55f,0.34f,woodDark);
            B(sx*(7.3f-i*0.52f),8.9f-i*0.52f,-6.24f,0.55f,0.55f,0.34f,woodDark); }
        // Cantonali in pietra alternati agli angoli
        for(int sx=-1;sx<=1;sx+=2)for(int sz=-1;sz<=1;sz+=2)
            for(int i=0;i<wallH;i++) if(i%2==0)
                B(sx*8.12f,2.1f+i,sz*6.12f,0.95f,0.9f,0.95f,i%4?stoneLight:stone);
        // --- Finestre incassate: telaio, croce, vetri ambra, davanzale,
        //     fioriera, persiane a stecche color tetto, tendina ---
        auto window=[&](float cx,float cz,int dir,bool sideWall){
            float wy=6.1f;
            auto W=[&](float a,float y,float out,float sa,float sy,float so,Color c){
                if(sideWall)B(cx+dir*out,y,cz+a,so,sy,sa,c); else B(cx+a,y,cz+dir*out,sa,sy,so,c); };
            W(0,wy,0.02f,2.7f,3.5f,0.5f,Color{58,40,28,255});            // incasso scuro
            for(int r=0;r<3;r++)for(int col=0;col<2;col++)                // vetri a gradiente
                W(-0.62f+col*1.24f,wy-1.05f+r*1.05f,0.30f,1.16f,0.98f,0.22f,
                  r==0?glowCore:(r==1?glow:glowDeep));
            W(0,wy+1.35f,0.42f,2.5f,0.55f,0.18f,Color{250,244,228,255}); // tendina
            W(0,wy,0.46f,0.34f,3.3f,0.2f,woodDark);                       // croce verticale
            W(0,wy,0.46f,2.6f,0.34f,0.2f,woodDark);                       // croce orizzontale
            W(-1.48f,wy,0.42f,0.5f,3.9f,0.55f,woodDark);                  // telai laterali
            W( 1.48f,wy,0.42f,0.5f,3.9f,0.55f,woodDark);
            W(0,wy+1.98f,0.42f,3.5f,0.55f,0.55f,woodDark);                // architrave
            W(0,wy-1.98f,0.55f,3.7f,0.45f,0.95f,stoneLight);              // davanzale pietra
            W(0,wy-2.55f,0.72f,3.1f,0.75f,0.85f,wood);                    // fioriera
            for(int i=0;i<6;i++){ float a=-1.3f+i*0.52f;
                W(a,wy-2.02f,0.72f,0.5f,0.5f,0.6f,Color{74,146,66,255});
                if(i%2==0)W(a,wy-1.72f,0.78f,0.34f,0.34f,0.34f,
                    i%4?Color{238,110,140,255}:Color{250,220,110,255}); }
            for(int s=-1;s<=1;s+=2){                                      // persiane a stecche
                W(s*2.25f,wy,0.30f,1.05f,3.6f,0.24f,shade(roof,0.82f));
                for(int i=0;i<6;i++)W(s*2.25f,wy-1.45f+i*0.58f,0.46f,0.95f,0.26f,0.14f,shade(roof,1.08f));
                W(s*1.78f,wy+1.2f,0.48f,0.22f,0.4f,0.2f,iron);
                W(s*1.78f,wy-1.2f,0.48f,0.22f,0.4f,0.2f,iron); }
        };
        if(st>=8){ window(-4.6f,6.18f,1,false); window(4.6f,6.18f,1,false);
                   window(-4.6f,-6.18f,-1,false); window(4.6f,-6.18f,-1,false);
                   window(8.18f,0,1,true); window(-8.18f,0,-1,true); }
        // --- Porta a assi + portico con tettoia tegole e lanterna ---
        if(st>=8){
            B(0,4.35f,6.05f,3.5f,5.9f,0.7f,Color{52,36,24,255});          // vano
            for(int i=0;i<4;i++)B(-1.2f+i*0.8f,4.25f,6.42f,0.74f,5.5f,0.34f,
                i%2?wood:woodLight);                                       // assi verticali
            for(int i=0;i<3;i++){ float y=2.3f+i*1.95f;
                B(0,y,6.66f,3.15f,0.42f,0.16f,iron);                       // fasce ferro
                for(int r=0;r<4;r++)B(-1.2f+r*0.8f,y,6.78f,0.2f,0.2f,0.12f,brass); }
            B(1.05f,4.35f,6.72f,0.55f,0.75f,0.22f,brass);                  // piastra maniglia
            B(1.05f,3.95f,6.86f,0.42f,0.42f,0.16f,iron);                   // anello
            B(0,6.35f,6.62f,1.1f,1.1f,0.2f,glow);                          // finestrella porta
            B(0,6.35f,6.76f,0.18f,1.1f,0.12f,iron); B(0,6.35f,6.76f,1.1f,0.18f,0.12f,iron);
            B(-1.95f,4.5f,6.3f,0.6f,6.4f,0.6f,woodDark);                   // stipiti+architrave
            B( 1.95f,4.5f,6.3f,0.6f,6.4f,0.6f,woodDark);
            B(0,7.85f,6.3f,4.6f,0.65f,0.65f,woodDark);
            B(0,0.85f,7.15f,4.8f,0.55f,1.7f,stoneLight);                   // gradini pietra
            B(0,0.32f,8.05f,5.6f,0.5f,1.5f,stone);
            for(int s=-1;s<=1;s+=2){                                       // pali portico
                B(s*3.1f,4.1f,8.7f,0.55f,7.4f,0.55f,woodDark);
                B(s*3.1f,0.75f,8.7f,1.0f,0.9f,1.0f,stone);
                B(s*3.1f,7.55f,8.7f,0.85f,0.5f,0.85f,wood);
                for(int i=0;i<4;i++)B(s*(3.1f-i*0.42f),7.15f-i*0.42f,8.7f,0.42f,0.42f,0.4f,woodDark); }
            for(int row=0;row<3;row++)for(int i=0;i<7;i++)                  // tettoia tegole
                B(-3.3f+i*1.1f,8.55f-row*0.42f,7.35f+row*0.85f,1.02f,0.3f,0.95f,
                  (i+row)%2?roof:shade(roof,0.8f));
            B(0,8.78f,6.75f,7.6f,0.42f,0.5f,woodDark);                     // trave tettoia
            B(2.55f,7.3f,6.75f,0.16f,0.9f,0.16f,iron);                     // lanterna porta
            B(2.55f,6.55f,6.75f,0.72f,0.85f,0.72f,glow);
            B(2.55f,7.08f,6.75f,0.95f,0.28f,0.95f,iron);
            B(2.55f,6.05f,6.75f,0.8f,0.24f,0.8f,iron);
        }
        // --- Tetto tegola per tegola: piramide a gradini, gronda, colmo ---
        if(st>=5){
            int layers=std::min(6,2+st-4); if(st>=9)layers=6;
            float roofBase=1.6f+wallH;
            B(0,roofBase+0.1f,0,17.6f,0.55f,13.6f,woodDark);               // gronda legno
            for(int i=0;i<16;i++){ float x=-8.25f+i*1.1f;                  // travetti gronda
                B(x,roofBase-0.28f,6.55f,0.4f,0.4f,0.9f,wood);
                B(x,roofBase-0.28f,-6.55f,0.4f,0.4f,0.9f,wood); }
            B(0,roofBase+0.02f,7.0f,17.8f,0.34f,0.5f,iron);                // grondaia
            B(8.75f,roofBase-2.6f,7.0f,0.42f,5.4f,0.42f,iron);             // pluviale
            for(int layer=0;layer<layers;layer++){
                float y=roofBase+0.75f+layer*0.92f;
                float hw=8.8f-layer*1.28f, hd=6.8f-layer*1.02f;
                B(0,y-0.32f,0,hw*2,0.5f,hd*2,shade(roof,0.55f));           // sotto-tetto scuro
                int nx=std::max(2,(int)(hw*2/1.12f)), nz=std::max(2,(int)(hd*2/1.12f));
                for(int i=0;i<nx;i++){ float x=-hw+0.56f+i*(hw*2-1.12f)/std::max(1,nx-1);
                    Color c=(i+layer)%2?roof:shade(roof,0.88f);
                    if(rnd(i*3+layer*17)<0.025f)c=Color{96,138,74,255};     // tegola muschio
                    B(x,y,hd-0.3f,1.04f,0.42f,1.15f,c);
                    B(x,y,-hd+0.3f,1.04f,0.42f,1.15f,shade(c,0.9f)); }
                for(int i=0;i<nz;i++){ float z=-hd+0.56f+i*(hd*2-1.12f)/std::max(1,nz-1);
                    Color c=(i+layer)%2?shade(roof,0.9f):shade(roof,0.74f);
                    B(hw-0.3f,y,z,1.15f,0.42f,1.04f,c);
                    B(-hw+0.3f,y,z,1.15f,0.42f,1.04f,shade(c,0.94f)); }
            }
            if(st>=9){ float topY=roofBase+0.75f+6*0.92f;
                B(0,topY-0.2f,0,3.4f,0.55f,1.9f,shade(roof,0.7f));         // colmo
                for(int i=0;i<3;i++)B(-1.1f+i*1.1f,topY+0.22f,0,1.0f,0.4f,1.5f,
                    i%2?shade(roof,1.12f):roof);                           // coppi colmo
                B(0,topY+0.95f,0,0.34f,1.1f,0.34f,brass);                  // pinnacolo
                B(0,topY+1.65f,0,0.62f,0.62f,0.62f,brass);
                // Dormer frontale con finestrella e mini-tetto tegole
                B(0,roofBase+2.5f,4.55f,2.6f,2.6f,1.7f,shade(wall,0.9f));
                B(0,roofBase+2.6f,5.5f,1.5f,1.7f,0.3f,glow);
                B(0,roofBase+2.6f,5.72f,0.2f,1.7f,0.14f,woodDark);
                B(0,roofBase+2.6f,5.72f,1.5f,0.2f,0.14f,woodDark);
                for(int row=0;row<2;row++)for(int i=0;i<3;i++)
                    B(-1.15f+i*1.15f,roofBase+4.15f-row*0.5f,4.9f+row*0.75f,1.08f,0.34f,0.95f,
                      (i+row)%2?roof:shade(roof,0.82f));
                // Camino a corsi di mattoni con cappello e fumo
                float chx=5.4f,chz=-2.2f;
                for(int i=0;i<6;i++){ float y=roofBase+2.6f+i*0.78f;
                    B(chx,y,chz,2.0f,0.72f,2.0f,i%2?Color{158,96,78,255}:Color{140,82,68,255});
                    B(chx,y+0.38f,chz,2.14f,0.16f,2.14f,stoneLight); }
                B(chx,roofBase+7.65f,chz,2.7f,0.5f,2.7f,stone);
                B(chx,roofBase+8.15f,chz,1.5f,0.55f,1.5f,Color{70,62,66,255});
                for(int i=0;i<4;i++){ float yy=roofBase+9.3f+i*1.55f+sinf(time*1.7f+i+ox)*0.35f;
                    B(chx+sinf(time+i+oz)*0.8f,yy,chz,1.4f+i*0.55f,1.05f,1.4f+i*0.55f,
                      Color{235,235,240,(unsigned char)(185-i*32)}); }
            }
        }
        // --- Cantiere: impalcatura a tavole, scala, corde, secchi, materiali ---
        if(st<9){
            for(int sx=-1;sx<=1;sx+=2)for(int sz=-1;sz<=1;sz+=2){
                B(sx*9.3f,6.2f,sz*7.3f,0.55f,12.4f,0.55f,wood);
                B(sx*9.3f,0.5f,sz*7.3f,1.1f,0.8f,1.1f,stone); }
            for(int lvl=0;lvl<3;lvl++){ float y=4.2f+lvl*3.6f;
                for(int i=0;i<8;i++)B(-8.4f+i*2.4f,y,7.3f,2.3f,0.32f,1.5f,i%2?woodLight:wood);
                B(0,y+1.7f,7.3f,18.8f,0.3f,0.3f,woodDark);
                B(0,y+0.85f,7.3f,18.8f,0.22f,0.22f,wood); }
            for(int i=0;i<9;i++)B(10.15f,1.2f+i*1.25f,3.2f,0.34f,0.3f,1.7f,woodLight); // scala pioli
            B(10.15f,6.2f,2.45f,0.36f,12.2f,0.36f,woodDark);
            B(10.15f,6.2f,3.95f,0.36f,12.2f,0.36f,woodDark);
            B(-9.3f,10.6f,0,0.16f,3.4f,0.16f,Color{196,172,128,255});      // corda+secchio
            B(-9.3f,8.6f,0,0.95f,1.0f,0.95f,iron);
            for(int i=0;i<5;i++)B(-6.5f+i*0.2f,0.55f+i*0.52f,9.6f,4.6f-i*0.35f,0.48f,1.1f,woodLight); // tavole
            for(int i=0;i<4;i++)for(int j=0;j<3;j++)                        // pila mattoni
                B(6.8f+(j%2)*0.7f,0.5f+i*0.62f,9.4f+j*0.85f,1.5f,0.55f,0.78f,
                  (i+j)%2?Color{158,96,78,255}:Color{140,82,68,255});
        }
        // --- Giardino: sentiero lastre, recinto, aiuole, cespugli, props ---
        if(st>=8){
            for(int i=0;i<4;i++)B((i%2?0.35f:-0.35f),0.16f,9.6f+i*1.65f,2.6f,0.3f,1.45f,
                i%2?stoneLight:stone);                                      // lastre sentiero
            for(int sx=-1;sx<=1;sx+=2){
                for(int i=0;i<5;i++){ float x=sx*(3.6f+i*1.85f);
                    B(x,1.15f,13.6f,0.42f,2.3f,0.42f,woodDark);
                    B(x,2.42f,13.6f,0.58f,0.3f,0.58f,wood); }
                B(sx*7.3f,1.85f,13.6f,7.8f,0.34f,0.3f,wood);
                B(sx*7.3f,0.95f,13.6f,7.8f,0.3f,0.28f,woodLight); }
            B(-2.9f,1.5f,13.6f,0.4f,3.0f,0.4f,woodDark);                    // cancello
            B(2.9f,1.5f,13.6f,0.4f,3.0f,0.4f,woodDark);
            B(-1.45f,1.35f,13.6f,2.7f,1.9f,0.22f,wood);
            for(int i=0;i<4;i++)B(-2.45f+i*0.68f,1.35f,13.78f,0.3f,1.9f,0.14f,woodDark);
            for(int sx=-1;sx<=1;sx+=2){                                     // aiuole fiorite
                B(sx*6.4f,0.42f,9.8f,5.2f,0.8f,3.0f,Color{96,68,46,255});
                B(sx*6.4f,0.9f,9.8f,5.4f,0.3f,3.2f,woodDark);
                for(int i=0;i<9;i++){ float x=sx*6.4f-2.1f+(i%3)*2.1f, z=9.0f+(i/3)*0.95f;
                    B(x,1.35f,z,0.62f,0.7f,0.62f,Color{70,140,62,255});
                    B(x,1.85f,z,0.4f,0.4f,0.4f,i%3==0?Color{238,110,140,255}:
                        i%3==1?Color{250,220,110,255}:Color{245,245,255,255}); } }
            for(int sx=-1;sx<=1;sx+=2){                                     // cespugli angolo
                B(sx*9.6f,1.15f,6.4f,2.5f,2.3f,2.5f,Color{62,124,58,255});
                B(sx*9.6f,2.55f,6.4f,1.8f,0.9f,1.8f,Color{82,152,70,255});
                for(int i=0;i<5;i++)B(sx*9.6f-0.8f+rnd(i+sx*9)*1.6f,1.6f+rnd(i+40)*1.3f,7.75f,
                    0.34f,0.34f,0.3f,Color{250,190,90,255}); }
            // Legnaia laterale: tronchi con teste chiare + tettoia
            for(int r=0;r<3;r++)for(int i=0;i<4;i++){
                B(9.55f,0.75f+r*0.95f,-3.4f+i*1.05f,1.9f,0.88f,0.95f,(r+i)%2?woodDark:wood);
                B(10.55f,0.75f+r*0.95f,-3.4f+i*1.05f,0.18f,0.7f,0.78f,woodLight); }
            B(9.55f,3.55f,-1.85f,2.6f,0.32f,5.2f,shade(roof,0.85f));
            // Casse con listelli + barile a doghe + panca
            B(-9.7f,1.25f,2.6f,2.7f,2.5f,2.7f,woodLight);
            B(-9.7f,1.25f,4.02f,2.85f,0.4f,0.2f,woodDark);
            B(-9.7f,2.62f,2.6f,2.85f,0.3f,2.85f,wood);
            B(-9.7f,1.25f,2.6f,0.4f,2.6f,2.85f,woodDark);
            B(-9.6f,3.75f,2.7f,2.0f,1.9f,2.0f,wood);
            B(-9.6f,3.75f,3.78f,2.15f,0.34f,0.18f,woodDark);
            for(int i=0;i<3;i++)B(-9.8f,0.75f+i*0.95f,-1.6f,2.15f-i*0.22f,0.9f,2.15f-i*0.22f,wood);
            B(-9.8f,1.25f,-1.6f,2.32f,0.3f,2.32f,iron);
            B(-9.8f,2.35f,-1.6f,2.05f,0.28f,2.05f,iron);
            B(6.9f,1.05f,8.9f,3.6f,0.42f,1.25f,woodLight);                  // panca
            B(5.6f,0.45f,8.9f,0.45f,0.9f,1.05f,woodDark);
            B(8.2f,0.45f,8.9f,0.45f,0.9f,1.05f,woodDark);
            B(6.9f,2.15f,8.35f,3.6f,0.36f,0.3f,wood);
            // Rampicante angolo frontale
            for(int i=0;i<7;i++){ float y=2.0f+i*1.05f;
                B(-8.35f+sinf(i*1.7f+ox)*0.4f,y,6.45f,0.85f,0.95f,0.4f,
                  i%2?Color{70,140,62,255}:Color{88,164,74,255});
                if(i%3==0)B(-8.0f,y+0.4f,6.6f,0.34f,0.34f,0.3f,Color{238,140,180,255}); }
            // Lanterna giardino su palo curvo
            B(-4.9f,3.1f,12.6f,0.42f,6.2f,0.42f,woodDark);
            B(-4.35f,6.35f,12.6f,1.5f,0.36f,0.36f,woodDark);
            B(-3.75f,5.75f,12.6f,0.14f,0.85f,0.14f,iron);
            B(-3.75f,5.05f,12.6f,0.78f,0.95f,0.78f,glow);
            B(-3.75f,5.65f,12.6f,1.05f,0.3f,1.05f,iron);
        }
        return base;
    };
    // --- Villaggio organico: nuclei irregolari, case distanziate, sentieri
    // curvi in lastre, giardini/alberi tra gli edifici. Niente griglia,
    // niente piazza rettangolare, niente file dritte di bancarelle/recinti.
    auto hash01=[&](int i){ return ((unsigned)(i*2654435761u)>>13)%1000/1000.0f; };
    auto slab=[&](float ox,float oz,float sx,float sz,Color c,float lift=0.22f){
        voxBox(Vector3{gx+ox*u,groundAt(ox,oz),gz+oz*u},0,lift*u,0,sx*u,0.42f*u,sz*u,c); };
    auto clearing=[&](float cx,float cz,float rx,float rz,int seed,Color base){
        for(float x=-rx;x<=rx;x+=2.55f)for(float z=-rz;z<=rz;z+=2.55f){
            float nx=x/rx,nz=z/rz; float wob=0.82f+0.30f*sinf(atan2f(nz,nx)*3.0f+seed*1.7f)
                +0.12f*sinf(x*0.23f+z*0.31f+seed);
            if(nx*nx+nz*nz>wob*wob)continue;
            int i=(int)((x+80)*3+(z+80)*7+seed*101);
            if(hash01(i)<0.13f)continue; // buchi d'erba nella pavimentazione
            Color c=hash01(i+9)<0.28f?shade(base,0.88f):(hash01(i+9)<0.72f?base:shade(base,1.07f));
            slab(cx+x+(hash01(i+3)-0.5f)*0.7f,cz+z+(hash01(i+5)-0.5f)*0.7f,
                 2.35f+hash01(i+7)*0.55f,2.35f+hash01(i+11)*0.55f,c,0.18f+hash01(i+13)*0.10f);
        } };
    auto pathCurve=[&](float x0,float z0,float cx,float cz,float x1,float z1,float width,int seed){
        float approx=hypotf(cx-x0,cz-z0)+hypotf(x1-cx,z1-cz);
        int steps=std::max(6,(int)(approx/2.15f));
        for(int i=0;i<=steps;i++){ float t=(float)i/steps, mt=1-t;
            float x=mt*mt*x0+2*mt*t*cx+t*t*x1;
            float z=mt*mt*z0+2*mt*t*cz+t*t*z1;
            float dx=2*mt*(cx-x0)+2*t*(x1-cx), dz=2*mt*(cz-z0)+2*t*(z1-cz);
            float len=std::max(0.001f,hypotf(dx,dz)); float px=-dz/len,pz=dx/len;
            float taper=0.72f+0.38f*sinf(t*3.14159f);
            for(int side=-1;side<=1;side+=2){
                float off=side*width*0.27f*taper+sinf(t*17+seed+side)*0.35f;
                int h=seed*1000+i*17+side*131;
                slab(x+px*off,z+pz*off,width*(0.48f+hash01(h)*0.18f)*taper,
                     2.0f+hash01(h+2)*0.8f,hash01(h+4)<0.3f?Color{205,186,154,255}:Color{222,203,168,255},
                     0.20f+hash01(h+6)*0.08f);
            }
            if(i%3==0){ // ciottoli e ciuffi ai bordi, mai una linea pulita
                float off=(i%2?1:-1)*width*0.62f;
                slab(x+px*off,z+pz*off,0.75f,0.75f,Color{158,152,146,255},0.38f);
                voxBox(Vector3{gx+(x-px*off)*u,groundAt(x-px*off,z-pz*off),gz+(z-pz*off)*u},
                       0,0.75f*u,0,0.55f*u,1.1f*u,0.55f*u,Color{86,158,72,255});
            }
        } };
    // Piazze e radure collegate, forme organiche sovrapposte
    clearing(0,1,27,19,3,Color{207,188,154,255});
    clearing(-15,11,13,10,7,Color{198,180,148,255});
    clearing(21,-19,16,11,11,Color{213,193,158,255});
    clearing(-35,39,17,11,17,Color{190,174,140,255});
    clearing(51,40,18,12,23,Color{196,184,150,255});
    // Strada principale a S + diramazioni curve verso ogni porta
    pathCurve(-86,48,-58,30,-34,35,6.2f,31);
    pathCurve(-34,35,-16,20,2,10,6.6f,37);
    pathCurve(2,10,24,-2,43,-16,6.2f,41);
    pathCurve(43,-16,64,-24,88,-38,5.6f,43);
    pathCurve(8,8,20,16,33,3,5.2f,47);       // casa principale
    pathCurve(-8,13,-24,24,-37,11,5.0f,53);  // casa blu
    pathCurve(18,-13,31,-24,41,-16,5.0f,59); // casa verde
    pathCurve(-13,-6,-31,-18,-45,-9,5.0f,61);// casa viola
    pathCurve(3,16,-3,38,5,43,4.8f,67);      // casa ambra
    pathCurve(-3,-14,-10,-38,-8,-47,4.8f,71);// casa ciano
    pathCurve(14,-8,20,-15,24,-20,5.4f,73);  // mercato
    pathCurve(-6,8,-12,10,-15,11,4.6f,79);   // pozzo
    // Case lontane tra loro, scale/orientamenti/specchi diversi
    Vector3 mainBase=house(34,18,std::min(stage,10),Color{150,62,52,255},Color{226,205,175,255},1.06f,-1.0f,1.0f);
    if(stage>=6) house(-38,26,std::min(10,stage-2),Color{70,110,160,255},Color{232,220,198,255},0.94f,-1.0f,-1.0f);
    if(stage>=10)house(42,-30,std::min(10,stage-4),Color{80,140,84,255},Color{238,226,205,255},0.90f,1.0f,-1.0f);
    if(stage>=14)house(-46,-24,10,Color{150,92,170,255},Color{230,214,200,255},1.08f,1.0f,1.0f);
    if(stage>=18)house(6,58,10,Color{210,150,60,255},Color{240,230,210,255},0.88f,-1.0f,-1.0f);
    if(lvl>=3)house(-8,-62,10,Color{90,170,190,255},Color{236,228,212,255},1.00f,1.0f,-1.0f);
    // Pozzo dettagliato spostato dal centro, in una sua radura
    Vector3 well={gx-15*u,groundAt(-15,11),gz+11*u};
    voxBox(well,0,1.5f*u,0,6.4f*u,3*u,6.4f*u,Color{150,148,158,255});
    for(int i=0;i<10;i++){ float a=i*0.628f;
        voxBox(well,cosf(a)*3.15f*u,3.15f*u,sinf(a)*3.15f*u,1.25f*u,0.65f*u,1.25f*u,
               i%2?Color{176,170,164,255}:Color{132,130,140,255}); }
    voxBox(well,0,3.25f*u,0,4.5f*u,.7f*u,4.5f*u,Color{70,150,220,255});
    voxBox(well,-3.4f*u,5.4f*u,0,.8f*u,7.6f*u,.8f*u,Color{130,92,56,255});
    voxBox(well,3.4f*u,5.4f*u,0,.8f*u,7.6f*u,.8f*u,Color{130,92,56,255});
    voxBox(well,0,8.2f*u,0,8.2f*u,.7f*u,.7f*u,Color{112,76,46,255});
    for(int r=0;r<3;r++)for(int i=0;i<7;i++)
        voxBox(well,(-3.6f+i*1.2f)*u,(9.7f-r*0.55f)*u,(r-1)*2.15f*u,1.12f*u,.55f*u,2.5f*u,
               (i+r)%2?Color{150,62,52,255}:Color{126,50,44,255});
    voxBox(well,0,6.7f*u,0,.18f*u,3.0f*u,.18f*u,Color{196,172,128,255});
    voxBox(well,0,4.9f*u,0,1.35f*u,1.5f*u,1.35f*u,Color{112,78,48,255});
    voxBox(well,0,5.72f*u,0,1.5f*u,.28f*u,1.5f*u,Color{66,64,76,255});
    // Bancarelle sparse intorno alla radura mercato, non in fila
    const Color stallCols[4]={{210,80,70,255},{80,140,210,255},{90,180,100,255},{230,180,70,255}};
    const float stallPos[4][3]={{13,-27,1.0f},{27,-13,0.88f},{33,-27,1.08f},{18,-8,0.82f}};
    int stalls=std::clamp(1+stage/5+lvl/2,1,4);
    for(int i=0;i<stalls;i++){ float sx=stallPos[i][0],sz=stallPos[i][1],ss=stallPos[i][2];
        Vector3 st={gx+sx*u,groundAt(sx,sz),gz+sz*u};
        voxBox(st,0,2*ss*u,0,8*ss*u,4*ss*u,5*ss*u,Color{170,124,76,255});
        for(int x=-4;x<=4;x+=4)for(int z=-2;z<=2;z+=4)
            voxBox(st,x*ss*u,5*ss*u,z*ss*u,.7f*u,6*ss*u,.7f*u,Color{130,92,56,255});
        for(int r=0;r<4;r++)for(int k=0;k<6;k++)
            voxBox(st,(-4.4f+k*1.76f)*ss*u,(8.5f-r*.5f)*ss*u,(r-1.5f)*1.85f*ss*u,
                   1.68f*ss*u,.55f*u,2.1f*ss*u,(k+r)%2?WHITE:stallCols[i]);
        for(int k=0;k<7;k++)voxBox(st,(-3.2f+k*1.08f)*ss*u,4.55f*ss*u,(k%2?1.35f:-0.4f)*ss*u,
            1.0f*u,1.0f*u,1.0f*u,k%3==0?Color{240,170,70,255}:k%3==1?Color{120,200,90,255}:Color{225,90,110,255});
        voxBox(st,5.2f*ss*u,1.2f*u,2.8f*ss*u,2.6f*u,2.4f*u,2.6f*u,Color{176,128,78,255});
        voxBox(st,-5.4f*ss*u,1.0f*u,-2.4f*ss*u,2.2f*u,2.0f*u,2.2f*u,Color{150,104,62,255});
    }
    { const Color svc[4]={{255,150,60,255},{186,130,255,255},{255,214,110,255},{120,255,150,255}};
      for(int i=0;i<stalls;i++){ float bob=sinf(time*2.4f+i*1.7f)*0.7f;
          Vector3 ip={gx+stallPos[i][0]*u,groundAt(stallPos[i][0],stallPos[i][1])+(13.0f+bob)*u,gz+stallPos[i][1]*u};
          voxBox(ip,0,0,0,2.0f*u,2.0f*u,2.0f*u,svc[i]);
          voxBox(ip,0,0,1.15f*u,1.0f*u,1.0f*u,0.4f*u,WHITE);
          voxBox(ip,0,-2.2f*u,0,0.55f*u,1.6f*u,0.55f*u,svc[i]); } }
    // Alberi dettagliati tra le case: tronchi a segmenti, chiome a grappoli
    auto tree=[&](float ox,float oz,float sc,Color leaf,Color leaf2,int seed){
        Vector3 tp={gx+ox*u,groundAt(ox,oz),gz+oz*u};
        for(int i=0;i<7;i++)voxBox(tp,sinf(i*0.7f+seed)*0.35f*u,(1.2f+i*1.35f)*sc*u,cosf(i*0.5f+seed)*0.25f*u,
            (1.55f-i*0.11f)*sc*u,1.5f*sc*u,(1.55f-i*0.11f)*sc*u,i%2?Color{112,76,46,255}:Color{92,60,36,255});
        for(int i=0;i<5;i++){ float a=seed+i*1.256f;
            voxBox(tp,cosf(a)*2.2f*sc*u,(8.2f+i%2)*sc*u,sinf(a)*2.2f*sc*u,2.6f*sc*u,.65f*u,.65f*u,Color{92,60,36,255}); }
        for(int i=0;i<34;i++){ float a=hash01(seed*100+i)*6.283f, rr=hash01(seed*100+i+40)*4.6f;
            float yy=9.2f+hash01(seed*100+i+80)*5.2f-(rr*rr)*0.10f;
            float s=(1.7f+hash01(seed*100+i+120)*1.7f)*sc;
            voxBox(tp,cosf(a)*rr*sc*u,yy*sc*u,sinf(a)*rr*sc*u,s*u,s*0.82f*u,s*u,
                   i%4==0?leaf2:(i%2?leaf:shade(leaf,0.82f))); }
        for(int i=0;i<7;i++){ float a=i*0.9f+seed;
            voxBox(tp,cosf(a)*4.4f*sc*u,(8.4f+(i%3))*sc*u,sinf(a)*4.4f*sc*u,.55f*u,.55f*u,.55f*u,
                   i%2?Color{255,170,200,255}:Color{255,225,120,255}); }
    };
    const float treePos[][3]={{-24,29,1.05f},{-4,34,0.9f},{18,34,1.15f},{52,28,1.0f},{58,-6,1.2f},
        {28,-42,0.95f},{-24,-34,1.1f},{-58,-8,1.0f},{-60,18,0.88f},{-18,-52,1.12f},
        {16,-58,0.92f},{-28,52,1.0f},{28,58,0.9f},{64,44,1.08f},{-66,-34,0.96f}};
    for(int i=0;i<15;i++){
        Color leaf=i%5==3?Color{238,150,190,255}:i%3==0?Color{66,142,66,255}:Color{82,164,74,255};
        tree(treePos[i][0],treePos[i][1],treePos[i][2],leaf,shade(leaf,1.18f),i+3);
    }
    // Orti curvi e aiuole libere nei vuoti tra case e sentieri
    auto garden=[&](float cx,float cz,float bend,int seed){
        for(int row=0;row<5;row++)for(int i=0;i<9;i++){
            float x=cx-8+i*2.0f, z=cz+row*2.3f+sinf(i*0.65f+seed)*bend;
            slab(x,z,1.8f,1.9f,row%2?Color{104,74,50,255}:Color{92,64,44,255},0.34f);
            voxBox(Vector3{gx+x*u,groundAt(x,z),gz+z*u},0,1.05f*u,0,.72f*u,1.15f*u,.72f*u,
                   (i+row)%3?Color{76,156,68,255}:Color{112,190,82,255});
            if((i+row)%4==0)voxBox(Vector3{gx+x*u,groundAt(x,z),gz+z*u},0,1.85f*u,0,.48f*u,.48f*u,.48f*u,
                   row%2?Color{245,120,90,255}:Color{255,220,110,255});
        } };
    garden(-35,38,1.5f,5); garden(51,39,-1.2f,9); garden(-58,42,1.0f,13);
    // Recinti ad arco spezzati intorno a orto/prato, con varchi
    auto fenceArc=[&](float cx,float cz,float rx,float rz,float a0,float a1){
        int n=std::max(4,(int)(fabsf(a1-a0)*9));
        for(int i=0;i<=n;i++){ float t=(float)i/n,a=a0+(a1-a0)*t;
            if(i%7==3)continue;
            float x=cx+cosf(a)*rx,z=cz+sinf(a)*rz;
            voxBox(Vector3{gx+x*u,groundAt(x,z),gz+z*u},0,1.55f*u,0,.58f*u,3.1f*u,.58f*u,Color{150,108,64,255});
            voxBox(Vector3{gx+x*u,groundAt(x,z),gz+z*u},0,2.65f*u,0,2.5f*u,.42f*u,.42f*u,Color{170,124,76,255});
            voxBox(Vector3{gx+x*u,groundAt(x,z),gz+z*u},0,1.45f*u,0,2.5f*u,.38f*u,.38f*u,Color{190,142,90,255});
        } };
    fenceArc(-35,43,15,10,3.4f,6.0f); fenceArc(51,44,17,11,0.2f,2.8f);
    fenceArc(-58,45,13,9,3.8f,6.1f);
    // Lanterne e stendardi lungo le curve, posizioni irregolari
    const float lampPos[][2]={{-30,31},{-12,17},{10,5},{30,-8},{48,-20},{-24,18},{24,12},
        {-32,-13},{8,34},{-6,-34},{18,-24},{-46,8},{58,12}};
    for(int i=0;i<13;i++){ float lx=lampPos[i][0],lz=lampPos[i][1];
        Vector3 lp={gx+lx*u,groundAt(lx,lz),gz+lz*u};
        voxBox(lp,0,4.5f*u,0,.75f*u,9*u,.75f*u,Color{92,70,52,255});
        voxBox(lp,0,9.35f*u,0,1.9f*u,.45f*u,1.9f*u,Color{70,52,42,255});
        voxBox(lp,0,8.45f*u,0,1.45f*u,1.45f*u,1.45f*u,Color{255,214,130,255});
        if(i%3==0){ voxBox(lp,1.35f*u,7.2f*u,0,2.2f*u,3.6f*u,.32f*u,stallCols[i%4]);
                    voxBox(lp,1.35f*u,7.2f*u,.24f*u,.9f*u,.9f*u,.18f*u,GOLD); }
    }
    // NPC: costruttori, abitanti su percorsi ellittici larghi e ondulati
    for(int i=0;i<3;i++){ float a=time*.30f+i*2.1f;
        float ox=34+cosf(a)*15,oz=18+sinf(a)*11;
        drawHero(Vector3{gx+ox*u,groundAt(ox,oz),gz+oz*u},-a,i%4,time*6+i,false,true,(i*7+3)%30); }
    int inhabitants=std::clamp(2+stage/3+lvl,2,10);
    for(int i=0;i<inhabitants;i++){
        float speed=0.055f+(i%4)*0.014f; float a=time*speed+i*2.399f;
        float rx=24+(i%4)*11,rz=17+(i%3)*9;
        float ox=cosf(a)*rx+sinf(a*3+i)*3.0f,oz=sinf(a)*rz+cosf(a*2+i)*2.5f;
        Vector3 npcPos{gx+ox*u,groundAt(ox,oz),gz+oz*u};
        drawHero(npcPos,atan2f(-sinf(a),-cosf(a)),i%4,time*6.5f+i*1.7f,false,true,(i*5+1)%30);
        if(i%3==(int)(time*0.25f)%3){ float by=13.5f*u+sinf(time*3+i)*0.35f*u; // bolla dialogo voxel
            voxBox(npcPos,0,by,0,5.2f*u,2.6f*u,0.7f*u,Color{248,244,232,235});
            voxBox(npcPos,-1.1f*u,by-1.7f*u,0,0.9f*u,1.1f*u,0.6f*u,Color{248,244,232,235});
            for(int d=0;d<3;d++)voxBox(npcPos,(-1.5f+d*1.5f)*u,by,0.45f*u,0.75f*u,0.75f*u,0.3f*u,Color{92,52,150,255}); }
    }
    drawHero(Vector3{gx+13*u,groundAt(13,-21),gz-21*u},3.14159f,1,sinf(time*2)*0.4f,false,true,26);
    float patrolA=time*0.10f;
    float patrolX=cosf(patrolA)*52,patrolZ=sinf(patrolA)*36+6;
    drawHero(Vector3{gx+patrolX*u,groundAt(patrolX,patrolZ),gz+patrolZ*u},
             atan2f(-sinf(patrolA),-cosf(patrolA)),2,time*7,false,true,1);
    // Cluster di casse/barili vicino a case e mercato, non una fila
    const float cratePos[][2]={{24,27},{45,9},{-29,35},{-48,17},{31,-39},{-56,-15},{4,47},{4,-51},{24,-29}};
    for(int i=0;i<9;i++){ float cx=cratePos[i][0],cz=cratePos[i][1];
        for(int k=0;k<3;k++){ float ox=cx+(k==1?3.2f:k==2?1.4f:0),oz=cz+(k==2?2.7f:0);
            float s=k==2?2.2f:3.1f;
            Vector3 cp={gx+ox*u,groundAt(ox,oz),gz+oz*u};
            voxBox(cp,0,(s*0.5f+(k==2?2.4f:0))*u,0,s*u,s*0.82f*u,s*u,k%2?Color{150,104,62,255}:Color{176,128,78,255});
            voxBox(cp,0,(s*0.5f+(k==2?2.4f:0))*u,(s*0.52f)*u,(s+0.18f)*u,.38f*u,.22f*u,Color{118,78,44,255});
            voxBox(cp,0,(s*0.94f+(k==2?2.4f:0))*u,0,(s+0.18f)*u,.3f*u,(s+0.18f)*u,Color{198,148,92,255});
        } }
    { Vector3 sp={gx+7*u,groundAt(7,14),gz+14*u}; // cartello al bivio curvo
      voxBox(sp,0,5*u,0,.75f*u,10*u,.75f*u,Color{112,76,46,255});
      voxBox(sp,2.4f*u,8.6f*u,0,5.4f*u,2.2f*u,.45f*u,Color{176,128,78,255});
      voxBox(sp,-2.2f*u,6.9f*u,0,4.6f*u,1.8f*u,.45f*u,Color{150,104,62,255});
      voxBox(sp,2.4f*u,8.6f*u,.32f*u,4.5f*u,.42f*u,.2f*u,Color{92,58,34,255});
      voxBox(sp,-4.7f*u,8.0f*u,0,1.65f*u,2.5f*u,1.65f*u,Color{255,214,130,255});
      voxBox(sp,5.8f*u,6.4f*u,0,3.1f*u,5.8f*u,.32f*u,Color{92,52,150,255});
      voxBox(sp,5.8f*u,6.4f*u,.24f*u,1.25f*u,1.25f*u,.18f*u,GOLD);
    }
    // Prati fioriti diffusi nei vuoti, densita' irregolare
    for(int i=0;i<150;i++){ float a=hash01(i*3+1)*6.283f,rr=18+hash01(i*3+2)*58;
        float ox=cosf(a)*rr,oz=sinf(a)*rr*0.78f+4;
        if(fabsf(ox)<24&&fabsf(oz)<17)continue;
        Vector3 fp={gx+ox*u,groundAt(ox,oz),gz+oz*u};
        voxBox(fp,0,0.85f*u,0,.52f*u,.68f*u,.52f*u,i%4==0?Color{255,150,190,255}:i%4==1?Color{255,225,120,255}:i%4==2?Color{245,245,255,255}:Color{190,150,255,255});
        voxBox(fp,0,0.38f*u,0,.26f*u,.7f*u,.26f*u,Color{70,150,70,255});
        if(i%5==0)voxBox(fp,0.8f*u,0.55f*u,0.4f*u,1.15f*u,.85f*u,1.15f*u,Color{76,150,68,255});
    }
    for(int i=0;i<7;i++){ float ox=66+i*1.8f,oz=-42+sinf(i)*2.0f;
        Vector3 cr={gx+ox*u,groundAt(ox,oz),gz+oz*u};
        voxBox(cr,0,(1.6f+i*0.5f)*u,0,1.15f*u,(3.2f+i)*u,1.15f*u,i%2?Color{150,90,255,255}:Color{96,220,255,255});
        voxBox(cr,0,(3.5f+i)*u,0,.62f*u,.9f*u,.62f*u,WHITE);
    }
    if(stage>=8)for(int i=0;i<4;i++){ float a=time*0.11f+i*1.7f;
        float ox=51+cosf(a)*(8+i*2.5f),oz=42+sinf(a)*(5+i*1.4f);
        Vector3 ap={gx+ox*u,groundAt(ox,oz)+1.1f*u,gz+oz*u};
        voxBox(ap,0,0,0,4.2f*u,2.6f*u,2.4f*u,i%2?Color{196,160,120,255}:Color{240,238,232,255});
        voxBox(ap,2.7f*u,.8f*u,0,1.8f*u,1.8f*u,1.8f*u,i%2?Color{170,132,96,255}:Color{230,226,220,255});
        for(int lx=-1;lx<=1;lx+=2)for(int lz=-1;lz<=1;lz+=2)
            voxBox(ap,lx*1.5f*u,-1.9f*u,lz*.8f*u,.65f*u,1.8f*u,.65f*u,Color{120,96,72,255}); }
}
static void drawGameActors(Vector3 playerPos,float playerVisualY,float yaw,float walkPhase,bool inDungeon){
    Vector3 pp={playerPos.x,playerVisualY,playerPos.z};
    if(inDungeon&&gGame.master){ for(int i=0;i<4;i++){ if(i==gGame.active)continue; float a=yaw+(i-1)*0.9f;
        Vector3 fp={pp.x+sinf(a)*0.16f,pp.y,pp.z-cosf(a)*0.16f}; if(dungeonWalkableWorld(fp.x,fp.z))drawHero(fp,yaw,i,gGame.time*7+i,false); } }
    drawHero(pp,yaw,gGame.active,walkPhase,gGame.attackTimer>0.12f);
    if(inDungeon){ for(auto&e:gGame.enemies)if(e.alive&&hypotf(e.pos.x-pp.x,e.pos.z-pp.z)<1.5f)drawEnemy(e,gGame.time); drawBoss(gGame.time);
        for(auto&pr:gGame.projectiles)if(pr.alive){DrawCube(pr.pos,0.026f,0.026f,0.026f,pr.color);
            DrawCube(Vector3{pr.pos.x-pr.vel.x*0.045f,pr.pos.y,pr.pos.z-pr.vel.z*0.045f},0.016f,0.016f,0.016f,WHITE);} }
    else drawVillageLife(gGame.time);
}
// --- UI snella ---
static void uiPanel(int x,int y,int w,int h){ DrawRectangle(x,y,w,h,Color{16,12,28,205}); DrawRectangleLines(x,y,w,h,Color{190,150,80,220}); }
static void drawGameUI(bool inDungeon,bool nearVillage){
    const HeroDef&h=HERO_DEFS[gGame.active]; HeroState&hs=gGame.heroes[gGame.active];
    float maxHp=h.hp+(hs.level-1)*12;
    for(int i=0;i<5;i++){ int filled=(hs.hp/maxHp*5)>i; DrawRectangle(28+i*34,28,26,22,filled?Color{235,70,80,255}:Color{70,44,58,255}); DrawRectangleLines(28+i*34,28,26,22,Color{255,220,190,255}); }
    DrawText(TextFormat("%s Lv%d  %s",h.name,hs.level,h.element),28,58,24,WHITE);
    DrawRectangle(28,88,220,8,Color{40,34,58,255}); DrawRectangle(28,88,(int)(220.0f*hs.xp/std::max(1,hs.level*100)),8,h.accent);
    for(int i=0;i<4;i++){ int y=118+i*48; DrawRectangle(28,y,38,38,i==gGame.active?HERO_DEFS[i].accent:Color{42,36,62,220});
        DrawText(TextFormat("%d",gGame.heroes[i].level),40,y+8,22,BLACK);
        DrawText(i==gGame.active?"attivo":ORDER_NAMES[gGame.orders[i]],74,y+9,20,Color{235,228,255,255}); }
    DrawText(TextFormat("Oro %d  Pozioni %d  Villaggio Lv%d",gGame.gold+gGame.runGold,gGame.potions,gGame.villageLevel),28,322,22,Color{255,224,150,255});
    if(inDungeon){ const char* dh=TextFormat("%s Lv%d%s  Loot %d  Kill %d",dungeonKindName(gGame.currentKind),gGame.dungeonLevel[gGame.currentKind],gGame.master?"  MAESTRO":"",gGame.runGold,gGame.kills);
        if(gGame.boss.active&&gGame.boss.alive)DrawText(dh,28,356,22,Color{255,232,190,255}); else DrawText(dh,960-MeasureText(dh,26)/2,28,26,Color{255,232,190,255}); }
    else if(nearVillage){ DrawText("Villaggio vivo - Y/V servizi",760,28,26,Color{255,232,190,255});
        DrawRectangle(760,62,400,10,Color{42,36,62,220});
        DrawRectangle(760,62,(int)(400*std::clamp(gGame.villageProgress,0.0f,1.0f)),10,Color{255,196,64,255});
        DrawText(TextFormat("Cantiere %d/24 - torna da un dungeon e sara' avanzato",gGame.buildStage),760,78,20,Color{235,228,255,255}); }
    const char* acts[5]={"X attacco","Y/RT abilita'","B/LT roll","LB/RB party","A interagisci"};
    for(int i=0;i<5;i++){int x=610+i*150;uiPanel(x,990,132,52);DrawText(acts[i],x+12,1005,20,WHITE);}
    if(inDungeon){ int alive=0; for(auto&e:gGame.enemies)if(e.alive)alive++;
        const char* obj=gGame.objectiveDone?"Obiettivo: raggiungi l'uscita viola":(gGame.boss.active&&gGame.boss.alive?"Obiettivo: sconfiggi il boss":"Obiettivo: esplora, loot e scheletri");
        DrawText(TextFormat("%s  |  nemici %d",obj,alive),28,386,21,Color{220,235,255,255}); }
    if(gGame.slowTimer>0)DrawText("TEMPO RALLENTATO",28,356,22,Color{150,240,230,255});
    if(gGame.abilityCd>0)DrawText(TextFormat("Abilita' %.1fs",gGame.abilityCd),610,962,20,Color{190,220,255,255});
    if(gGame.boss.active&&gGame.boss.alive){ uiPanel(520,52,880,96); DrawText(gGame.boss.name,960-MeasureText(gGame.boss.name,34)/2,64,34,Color{255,220,190,255});
        const char* bs=TextFormat("%s | fase %d/3 | %s | debolezza %s",gGame.boss.title,(int)gGame.boss.phase+1,BOSS_PATTERN_NAMES[gGame.boss.pattern],HERO_DEFS[gGame.boss.weakness].name);
        DrawText(bs,960-MeasureText(bs,20)/2,104,20,Color{235,220,255,255});
        DrawRectangle(560,132,800,14,Color{50,24,34,255});DrawRectangle(560,132,(int)(800*std::clamp(gGame.boss.hp/gGame.boss.maxHp,0.0f,1.0f)),14,Color{235,60,60,255});
        for(int i=1;i<3;i++)DrawRectangle(560+i*266,128,3,22,WHITE); }
    if(gGame.messageTimer>0){int tw=MeasureText(gGame.message,26);uiPanel(960-tw/2-18,850,tw+36,48);DrawText(gGame.message,960-tw/2,861,26,Color{255,238,200,255});}
    if(gGame.combo>=3){ const char* ct=TextFormat("COMBO x%d",gGame.combo);
        int cw=MeasureText(ct,34); DrawText(ct,1860-cw,208,34,gGame.combo>=15?Color{255,196,64,255}:WHITE);
        DrawRectangle(1860-cw,246,cw,7,Color{42,36,62,220});
        DrawRectangle(1860-cw,246,(int)(cw*std::clamp(gGame.comboTimer/2.6f,0.0f,1.0f)),7,Color{255,196,64,255}); }
    if(hs.hp/maxHp<0.35f&&gGame.potions>0&&!gGame.playerDead){
        const char* pp=TextFormat("HP bassi: H / D-pad destra = pozione (%d)",gGame.potions);
        int pw=MeasureText(pp,24); uiPanel(960-pw/2-16,792,pw+32,44);
        DrawText(pp,960-pw/2,802,24,Color{150,255,170,255}); }
    if(gGame.rollCd<=0&&inDungeon)DrawText("Roll pronto (B/LT)",760,962,20,Color{150,255,190,255});
    if(gGame.hurtFlash>0){ unsigned char ha=(unsigned char)(150.0f*gGame.hurtFlash/0.35f);
        DrawRectangle(0,0,1920,18,Color{220,40,50,ha}); DrawRectangle(0,1062,1920,18,Color{220,40,50,ha});
        DrawRectangle(0,0,18,1080,Color{220,40,50,ha}); DrawRectangle(1902,0,18,1080,Color{220,40,50,ha}); }
    if(gGame.rollCd>0)DrawText(TextFormat("Roll %.1fs",gGame.rollCd),760,962,20,Color{255,220,170,255});
    if(hs.hp/maxHp<0.30f){ unsigned char va=(unsigned char)(90+60*sinf(gGame.time*6));
        DrawRectangle(0,0,1920,26,Color{180,30,40,va}); DrawRectangle(0,1054,1920,26,Color{180,30,40,va});
        DrawRectangle(0,0,26,1080,Color{180,30,40,va}); DrawRectangle(1894,0,26,1080,Color{180,30,40,va}); }
    if(gGame.menu==1){ uiPanel(330,60,1260,920); DrawText("SET 30 x 7 = 210 prop  (Tab chiudi, Invio equipaggia)",380,82,32,Color{255,224,150,255});
        for(int i=0;i<30;i++){int col=i/15,row=i%15,x=380+col*610,y=132+row*48;const GearSetDef&g=GEAR_SETS[i];
            if(i==gGame.menuSel)DrawRectangle(x-10,y-5,580,44,Color{72,52,110,255});
            DrawRectangle(x,y,30,30,g.primary);DrawRectangle(x+7,y+7,16,16,g.accent);
            const char* rarTag=!strcmp(g.rarity,"Mitico")?"[M]":!strcmp(g.rarity,"Leggendario")?"[L]":!strcmp(g.rarity,"Epico")?"[E]":!strcmp(g.rarity,"Raro")?"[R]":!strcmp(g.rarity,"Non comune")?"[NC]":"[C]";
            DrawText(TextFormat("%s %s %d/7 %s",rarTag,g.name,ownedPieces(i),g.rarity),x+42,y+2,22,i==gGame.equippedSet?GOLD:WHITE);}
        const GearSetDef&g=GEAR_SETS[gGame.menuSel];
        DrawText(TextFormat("%s | %s | %d oro | DMG %.0f DEF %.0f SPD %.1f CRIT %.0f MAG %.0f",g.type,g.material,g.price,g.dmg,g.def,g.spd,g.crit,g.mag),380,862,24,WHITE);
        DrawText(TextFormat("Bonus 2: %s   4: %s   7: %s",g.bonus2,g.bonus4,g.bonus7),380,892,22,Color{190,230,255,255});
        { const GearSetDef&eq=GEAR_SETS[gGame.equippedSet];
          DrawText(TextFormat("vs equipaggiato %s: DMG %+.0f DEF %+.0f CRIT %+.0f MAG %+.0f  peso %.0f",
              eq.name,g.dmg-eq.dmg,g.def-eq.def,g.crit-eq.crit,g.mag-eq.mag,g.weight),980,862,22,Color{170,255,190,255}); }
        for(int pi=0;pi<7;pi++){int x=380+pi*92,y=918;bool own=gGame.owned[gGame.menuSel][pi];
            DrawRectangle(x,y,54,42,own?g.primary:Color{42,38,54,255});
            DrawRectangle(x+8,y+7,38,28,own?g.secondary:Color{58,52,72,255});
            DrawRectangle(x+19,y+13,16,16,own?g.accent:Color{90,84,104,255});
            DrawText(GEAR_PIECES[pi],x-2,y+45,15,own?WHITE:Color{150,144,164,255});} }
    if(gGame.menu==2){ uiPanel(560,150,800,760); DrawText(TextFormat("VILLAGGIO Lv%d  cantiere %d/24  (%.0f%%)",gGame.villageLevel,gGame.buildStage,gGame.villageProgress*100),620,190,34,Color{255,224,150,255});
        const char* items[10]={"Fabbro: potenzia arma (80 oro+2 minerali)","Incantatore: incanta (100 oro+1 cristallo)","Mercante: vendi materiali extra","Cucina: pozione (2 funghi+1 carne)","Bacheca missioni","Cambia ordine compagno","Ordini raccolta ora (60%)","Guaritore: cura party (30 oro)","Festa villaggio (5 foglie+3 carne)","Chiudi"};
        for(int i=0;i<10;i++){int y=252+i*56;if(i==gGame.menuSel)DrawRectangle(610,y-8,700,52,Color{72,52,110,255});DrawText(items[i],630,y,27,WHITE);}
        DrawText(TextFormat("Oro %d  Funghi %d Carne %d Foglie %d Minerali %d Cristalli %d Essenze %d",gGame.gold,gGame.materials[0],gGame.materials[1],gGame.materials[2],gGame.materials[3],gGame.materials[4],gGame.materials[5]),610,835,23,Color{220,235,255,255});
        const char* nextBuild=gGame.buildStage>=24?"Villaggio completo: festa e abitanti al massimo":
            gGame.buildStage<6?"Prossimo: nuove case e orti organici":
            gGame.buildStage<12?"Prossimo: mercato, pozzo e lanterne":
            gGame.buildStage<18?"Prossimo: piazza irregolare e servizi migliori":"Prossimo: case finali, animali e decorazioni";
        DrawText(nextBuild,610,868,21,Color{170,255,190,255}); }
    if(gGame.menu==3){ uiPanel(560,170,800,720);
        DrawText("PAUSA / SETTINGS",760,205,36,Color{255,224,150,255});
        DrawText("LB/RB scheda - stick/D-pad - sinistra/destra regola - B chiudi",620,252,21,Color{210,220,255,255});
        char rows[7][96];
        snprintf(rows[0],96,"Volume effetti        %3.0f%%",gGame.volume*100);
        snprintf(rows[1],96,"Volume musica         %3.0f%%",gGame.musicVolume*100);
        snprintf(rows[2],96,"Audio muto            %s",gGame.muted?"SI":"NO");
        snprintf(rows[3],96,"Particelle            %3.0f%%",gGame.particleScale*100);
        snprintf(rows[4],96,"Camera shake          %3.0f%%",gGame.shakeScale*100);
        snprintf(rows[5],96,"Salva ora (v2 + backup)");
        snprintf(rows[6],96,"Chiudi");
        for(int i=0;i<7;i++){int y=320+i*68;
            if(i==gGame.menuSel)DrawRectangle(610,y-8,700,52,Color{72,52,110,255});
            DrawText(rows[i],640,y,28,WHITE);
            if(i<5&&i!=2){DrawRectangle(1050,y+8,220,16,Color{42,36,62,255});
                float f=i==0?gGame.volume:(i==1?gGame.musicVolume:(i==3?gGame.particleScale/1.5f:gGame.shakeScale/1.5f));
                DrawRectangle(1050,y+8,(int)(220*std::clamp(f,0.0f,1.0f)),16,Color{255,196,64,255});} }
        DrawText(TextFormat("FPS %d  qualita' auto %.0f%%",GetFPS(),gAutoQuality*100),640,788,23,Color{170,255,190,255});
        DrawText(TextFormat("Villaggio Lv%d - dungeon max Lv%d - kill %d",gGame.villageLevel,
            *std::max_element(gGame.dungeonLevel,gGame.dungeonLevel+5),gGame.kills),640,820,23,Color{220,235,255,255}); }
}

int main(int argc, char** argv) {
    // Modalita' report: ./main.exe --bench [N] genera N mondi senza finestra,
    // scrive i report (percentuali, raggiungibilita', conteggi, tempi) ed esce.
    if (argc >= 2 && strcmp(argv[1], "--bench") == 0) {
        int count = (argc >= 3) ? atoi(argv[2]) : 5;
        if (count < 1) count = 5;
        for (int i = 0; i < count; i++) {
            uint32_t seed = 20261224u + (uint32_t)i * 7919u;
            Vector2 startNode = { WORLD_X * 0.5f, WORLD_Z * 0.5f };
            generateWorld(seed, startNode);
        }
        return 0;
    }
    // Modalita' autotest (sviluppo): --autotest N [--seed S] [--shot file.png]
    // [--frames prefix] muove il player da solo per N frame a dt fisso 1/60,
    // salva screenshot/frame e stampa FPS reali. Serve per confronti prima/dopo.
    int autotestFrames = 0;
    uint32_t autotestSeed = 20261224u;
    const char* autotestShot = nullptr;
    const char* autotestFramesPrefix = nullptr;
    const char* autotestView = nullptr; // edge|cave|village|forest|portal|water
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--autotest") == 0 && i + 1 < argc) autotestFrames = atoi(argv[++i]);
        else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) autotestSeed = (uint32_t)strtoul(argv[++i], nullptr, 10);
        else if (strcmp(argv[i], "--shot") == 0 && i + 1 < argc) autotestShot = argv[++i];
        else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) autotestFramesPrefix = argv[++i];
        else if (strcmp(argv[i], "--view") == 0 && i + 1 < argc) autotestView = argv[++i];
        else if (strcmp(argv[i], "--env") == 0 && i + 1 < argc) {
            const char* e = argv[++i]; gEnv.preset = true;
            if (strcmp(e,"day")==0) { gEnv.dayT=0.25f; gEnv.weather=0; gEnv.season=1; }
            else if (strcmp(e,"sunset")==0) { gEnv.dayT=0.50f; gEnv.weather=0; gEnv.season=2; }
            else if (strcmp(e,"dawn")==0) { gEnv.dayT=0.02f; gEnv.weather=0; gEnv.season=0; }
            else if (strcmp(e,"night")==0) { gEnv.dayT=0.75f; gEnv.weather=0; gEnv.season=1; }
            else if (strcmp(e,"rain")==0) { gEnv.dayT=0.30f; gEnv.weather=1; gEnv.season=2; }
            else if (strcmp(e,"snow")==0) { gEnv.dayT=0.28f; gEnv.weather=2; gEnv.season=3; }
            else if (strcmp(e,"fog")==0) { gEnv.dayT=0.08f; gEnv.weather=3; gEnv.season=2; }
            else if (strcmp(e,"spring")==0) { gEnv.dayT=0.22f; gEnv.weather=0; gEnv.season=0; }
            else if (strcmp(e,"autumn")==0) { gEnv.dayT=0.38f; gEnv.weather=0; gEnv.season=2; }
            else if (strcmp(e,"winter")==0) { gEnv.dayT=0.30f; gEnv.weather=2; gEnv.season=3; }
        }
    }
    const bool autotest = autotestFrames > 0;

    // MSAA 4x: senza, i bordi dei voxel da pochi pixel scintillano in movimento
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(1280, 720, "Voxel - Sagoma Organica + Third Person");
    initAudioGame(autotest); saveSelfTest();
    // Clip planes stretti sulla scena reale: i default raylib (0.01..1000)
    // sprecano la precisione del depth buffer e creano z-fighting.
    rlSetClipPlanes(0.1, 80.0);
    SetTargetFPS(autotest ? 0 : 60);
    // Supersampling 1.5x: render a 1920x1080, downscale a 1280x720.
    // I voxel da pochi pixel senza supersampling scintillano a ogni
    // movimento della camera, MSAA da solo non basta.
    RenderTexture2D renderTarget = LoadRenderTexture(1920, 1080);
    SetTextureFilter(renderTarget.texture, TEXTURE_FILTER_BILINEAR);

    // Seed casuale a ogni avvio: uso l'orologio ad alta risoluzione.
    // Cosi' ogni lancio genera una mappa nuova. In autotest seed fisso.
    uint32_t seed = autotest ? autotestSeed
        : (uint32_t)std::chrono::high_resolution_clock::now().time_since_epoch().count();

    Vector2 startNode = { WORLD_X * 0.5f, WORLD_Z * 0.5f };
    generateWorld(seed, startNode);

    int autotestSpawnHeight = -1;
    if (autotest && autotestView && strcmp(autotestView, "edge") == 0) {
        // Bordo isola con void e picchi nella direzione di vista iniziale:
        // verifica dissolvenza coni e chiusura scogliera.
        int bestScore = -1;
        for (int z = 40; z < WORLD_Z - 180; z += 2) for (int x = 40; x < WORLD_X - 180; x += 2) {
            int h = heightMap[mapIdx(x, z)];
            if (h <= 0 || h > 62 || shapeMask[mapIdx(x, z)] < 0.5f) continue;
            bool blocked = false;
            for (int dz = -80; dz <= 0 && !blocked; dz += 8) for (int dx = 0; dx <= 80; dx += 8) {
                if (heightMap[mapIdx(x + dx, z + dz)] > h + 12) blocked = true;
            }
            if (blocked) continue;
            int voidCells = 0, peakCells = 0;
            for (int dz = -160; dz <= 20; dz += 8) for (int dx = -20; dx <= 160; dx += 8) {
                int nx = x + dx, nz = z + dz;
                if (nx < 0 || nx >= WORLD_X || nz < 0 || nz >= WORLD_Z) continue;
                if (heightMap[mapIdx(nx, nz)] <= 0) voidCells++;
                for (int y = 24; y < WORLD_Y - 2; y += 8) {
                    uint8_t id = gridData[gridIdx(nx, y, nz)];
                    if (id == VOID_PEAK || id == VOID_ROCK) { peakCells++; break; }
                }
            }
            if (voidCells < 120 || peakCells < 8) continue;
            int score = peakCells * 4 + voidCells;
            if (score > bestScore) {
                bestScore = score;
                startNode = { (float)x, (float)z };
                autotestSpawnHeight = h;
            }
        }
        printf("AUTOTEST_VIEW edge cell=%.0f,%.0f score=%d\n", startNode.x, startNode.y, bestScore);
    } else if (autotest && autotestView && strcmp(autotestView, "cave") == 0) {
        // Pavimento di grotta sotto la superficie: verifica pareti/fondo
        // e decorazioni appoggiate, senza buchi verso il void.
        int bestScore = -1;
        for (int z = 20; z < WORLD_Z - 20; z += 2) for (int x = 20; x < WORLD_X - 20; x += 2) {
            int surf = heightMap[mapIdx(x, z)];
            if (surf < 70) continue;
            for (int y = surf - 16; y >= 14; y--) {
                if (gridData[gridIdx(x, y, z)] != AIR) continue;
                if (gridData[gridIdx(x, y - 1, z)] == AIR) continue;
                if (gridData[gridIdx(x, y + 1, z)] != AIR) continue;
                int airCells = 0, decoCells = 0;
                for (int dz = -14; dz <= 14; dz += 2) for (int dx = -14; dx <= 14; dx += 2) {
                    for (int dy = 0; dy <= 8; dy += 2) {
                        uint8_t id = gridData[gridIdx(x + dx, y + dy, z + dz)];
                        if (id == AIR) airCells++;
                        else if (id > VOID_ROCK) decoCells++;
                    }
                }
                int score = airCells + decoCells * 12;
                if (score > bestScore) {
                    bestScore = score;
                    startNode = { (float)x, (float)z };
                    autotestSpawnHeight = y - 1;
                }
                break;
            }
        }
        printf("AUTOTEST_VIEW cave cell=%.0f,%.0f floor=%d score=%d\n",
               startNode.x, startNode.y, autotestSpawnHeight, bestScore);
    }


    bool autotestSpotView = false;
    Vector2 autotestPropSpot{0,0}; bool autotestPropSpotOk=false;
    if (autotest && autotestView) {
        Vector2 spot{0,0}; float off = 0.0f; bool haveSpot = false;
        if (strcmp(autotestView,"grove")==0 && !gVegClusters.empty()) {
            spot = Vector2{gVegClusters[0].x, gVegClusters[0].z}; off = 46.0f; haveSpot = true;
        } else if (strcmp(autotestView,"ruins")==0 && !gRuinClusters.empty()) {
            spot = Vector2{gRuinClusters[std::min<size_t>(1, gRuinClusters.size()-1)].x, gRuinClusters[std::min<size_t>(1, gRuinClusters.size()-1)].z}; off = 34.0f; haveSpot = true;
        } else if (strcmp(autotestView,"bridge")==0 && !gBridgeSpots.empty()) {
            spot = gBridgeSpots[0]; off = 24.0f; haveSpot = true;
        } else if (strcmp(autotestView,"water")==0 && !gLakeSpots.empty()) {
            spot = gBridgeSpots.empty() ? gLakeSpots[0] : gBridgeSpots[0]; off = 29.0f; haveSpot = true;
        } else if (strcmp(autotestView,"garden")==0 && gGardenSpotOk) { spot=gGardenSpot; off=18.0f; haveSpot=true;
        } else if (strcmp(autotestView,"village")==0 && gDetailVillageSpotOk) { spot=gDetailVillageSpot; off=30.0f; haveSpot=true;
        } else if (strcmp(autotestView,"house")==0 && gHutSpotOk) { spot=gHutSpot; off=17.0f; haveSpot=true;
        } else if (strcmp(autotestView,"stall")==0 && gStallSpotOk) { spot=gStallSpot; off=15.0f; haveSpot=true;
        } else if (strcmp(autotestView,"well")==0 && gWellSpotOk) { spot=gWellSpot; off=15.0f; haveSpot=true;
        } else if (strcmp(autotestView,"tent")==0 && gTentSpotOk) { spot=gTentSpot; off=16.0f; haveSpot=true;
        } else if (strcmp(autotestView,"oven")==0 && gOvenSpotOk) { spot=gOvenSpot; off=14.0f; haveSpot=true;
        } else if (strcmp(autotestView,"statue")==0 && gStatueSpotOk) { spot=gStatueSpot; off=16.0f; haveSpot=true;
        } else if (strcmp(autotestView,"arch")==0 && gArchSpotOk) { spot=gArchSpot; off=19.0f; haveSpot=true;
        } else if (strcmp(autotestView,"altar")==0 && gAltarSpotOk) { spot=gAltarSpot; off=19.0f; haveSpot=true;
        } else if (strcmp(autotestView,"mine")==0 && gMineSpotOk) { spot=gMineSpot; off=17.0f; haveSpot=true;
        } else if (strcmp(autotestView,"portal")==0 && gPortalSiteOk) { spot=gPortalSite; off=34.0f; haveSpot=true;
        } else if (strcmp(autotestView,"portalclose")==0 && gPortalSiteOk) { spot=gPortalSite; off=24.0f; haveSpot=true;
        } else if (strcmp(autotestView,"ruinsentrance")==0 && !gDungeonEntrances.empty()) {
            spot=Vector2{gDungeonEntrances[0].x,gDungeonEntrances[0].z}; off=30.0f; haveSpot=true;
        } else if (strcmp(autotestView,"dungeontour")==0 && !gDungeonEntrances.empty()) {
            spot=Vector2{gDungeonEntrances[0].x,gDungeonEntrances[0].z}; off=30.0f; haveSpot=true;
        } else if (strcmp(autotestView,"biometour")==0 && !gDungeonEntrances.empty()) {
            int idx=0; for(int i=0;i<(int)gDungeonEntrances.size();i++) if(gDungeonEntrances[i].kind==1) idx=i;
            spot=Vector2{gDungeonEntrances[idx].x,gDungeonEntrances[idx].z}; off=30.0f; haveSpot=true;
        } else if (strncmp(autotestView,"aaa",3)==0) {
            // Viste demo grafica AAA: preset ambiente + spot coerente
            gEnv.preset = true;
            if (strcmp(autotestView,"aaaday")==0) { gEnv.dayT=0.25f; gEnv.weather=0; gEnv.season=1; if(gDetailVillageSpotOk){spot=gDetailVillageSpot;off=34.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaasunset")==0) { gEnv.dayT=0.50f; gEnv.weather=0; gEnv.season=2; if(gDetailVillageSpotOk){spot=gDetailVillageSpot;off=34.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaanight")==0) { gEnv.dayT=0.75f; gEnv.weather=0; gEnv.season=1; if(gPortalSiteOk){spot=gPortalSite;off=36.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaarain")==0) { gEnv.dayT=0.30f; gEnv.weather=1; gEnv.season=2; if(gDetailVillageSpotOk){spot=gDetailVillageSpot;off=34.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaafog")==0) { gEnv.dayT=0.08f; gEnv.weather=3; gEnv.season=2; if(!gRuinClusters.empty()){spot=Vector2{gRuinClusters[0].x,gRuinClusters[0].z};off=40.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaagiant")==0) { gEnv.dayT=0.36f; if(gGiantTreeOk){spot=gGiantTreeSpot;off=48.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaariver")==0) { gEnv.dayT=0.28f; if(gRiverOk){spot=gRiverSpot;off=40.f;haveSpot=true;} }
            else if (strcmp(autotestView,"aaaisland")==0) { gEnv.dayT=0.34f; gEnv.season=0; if(gIslandOk){spot=gIslandSpot;off=52.f;haveSpot=true;} }
            printf("AAA_VIEW %s dayT=%.2f weather=%s season=%s spot=%.0f,%.0f have=%d\n", autotestView, gEnv.dayT, envWeatherName(gEnv.weather), envSeasonName(gEnv.season), spot.x, spot.y, haveSpot?1:0);
        } else if (strcmp(autotestView,"forestentrance")==0 || strcmp(autotestView,"mountainentrance")==0 || strcmp(autotestView,"celestialentrance")==0) {
            int want=strcmp(autotestView,"forestentrance")==0?1:(strcmp(autotestView,"mountainentrance")==0?2:3);
            for(auto&e:gDungeonEntrances) if(e.kind==want){spot=Vector2{e.x,e.z};off=30.0f;haveSpot=true;}
        }
        if (haveSpot) {
            for (int a = 0; a < 16 && !autotestSpotView; a++) {
                float ang = 0.785f + (float)a * 0.3927f;
                int x = (int)(spot.x + cosf(ang) * off), z = (int)(spot.y + sinf(ang) * off);
                if (x < 40 || x >= WORLD_X - 40 || z < 40 || z >= WORLD_Z - 40) continue;
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] < 0.86f || terrainTopBlock(x, z) != SLOPE) continue;
                bool clear = true;
                int clearR = (off < 26.0f) ? 2 : 5;
                for (int dz2 = -clearR; dz2 <= clearR && clear; dz2++) for (int dx2 = -clearR; dx2 <= clearR; dx2++)
                    if (decoOccupancy[mapIdx(x + dx2, z + dz2)]) clear = false;
                if (!clear) continue;
                startNode = Vector2{(float)x, (float)z};
                autotestSpawnHeight = heightMap[idx];
                autotestSpotView = true;
            }
            autotestPropSpot = spot; autotestPropSpotOk = autotestSpotView;
            if (!autotestSpotView) { // anelli crescenti attorno allo spot: fiume/isola
                for (int ring = 28; ring <= 110 && !autotestSpotView; ring += 8)
                    for (int a = 0; a < 16 && !autotestSpotView; a++) {
                        float ang = (float)a * 0.3927f;
                        int sx = (int)spot.x + (int)roundf(cosf(ang) * ring);
                        int sz = (int)spot.y + (int)roundf(sinf(ang) * ring);
                        if (sx < 4 || sx >= WORLD_X - 4 || sz < 4 || sz >= WORLD_Z - 4) continue;
                        if (shapeMask[mapIdx(sx,sz)] < 0.84f || terrainTopBlock(sx,sz) != SLOPE) continue;
                        if (pathMask[mapIdx(sx,sz)] > 0.02f) continue;
                        startNode = Vector2{(float)sx,(float)sz}; autotestSpawnHeight = heightMap[mapIdx(sx,sz)]; autotestSpotView = true; autotestPropSpotOk = true;
                    }
            }
            printf("AUTOTEST_SPOT %s spot=%.0f,%.0f spawn=%.0f,%.0f ok=%d scatter=%d\n",
                   autotestView, spot.x, spot.y, startNode.x, startNode.y,
                   autotestSpotView ? 1 : 0, (int)gScatter.size());
        }
    }
    if (!autotestSpotView && autotest && autotestView && (strcmp(autotestView,"village")==0||strcmp(autotestView,"forest")==0||
        strcmp(autotestView,"portal")==0||strcmp(autotestView,"water")==0||
        strcmp(autotestView,"grove")==0||strcmp(autotestView,"ruins")==0||strcmp(autotestView,"bridge")==0)) {
        int bestScore=-1;
        for(int z=40;z<WORLD_Z-40;z+=2) for(int x=40;x<WORLD_X-40;x+=2){
            size_t idx=mapIdx(x,z); int h=heightMap[idx];
            if(h<=0||shapeMask[idx]<.86f||terrainTopBlock(x,z)!=SLOPE) continue;
            int score=0;
            for(int dz=-46;dz<=46;dz+=3) for(int dx=-46;dx<=46;dx+=3){
                int nx=x+dx,nz=z+dz; if(nx<1||nx>=WORLD_X-1||nz<1||nz>=WORLD_Z-1) continue; size_t ni=mapIdx(nx,nz);
                if(decoOccupancy[ni]) score+=2;
                int nh=heightMap[ni];
                for(int y=nh+1;y<std::min(WORLD_Y-1,nh+22);y+=2){
                    uint8_t id=gridData[gridIdx(nx,y,nz)];
                    if(strcmp(autotestView,"village")==0&&(id==PLASTER||id==ROOF_RED||id==CLOTH_BLUE||id==STONE_BRICK)) score+=6;
                    if(strcmp(autotestView,"forest")==0&&(id==LEAVES||id==LEAVES_DARK||id==MOSS)) score+=3;
                    if(strcmp(autotestView,"portal")==0&&(id==PORTAL||id==CRYSTAL_PURPLE)) score+=10;
                    if(strcmp(autotestView,"water")==0&&(id==WATER||id==WATER_DEEP||id==WATER_FOAM)) score+=12;
                    if(strcmp(autotestView,"grove")==0&&(id==LEAVES||id==LEAVES_DARK||id==LEAVES_LIGHT)) score+=4;
                    if(strcmp(autotestView,"ruins")==0&&(id==STONE_BRICK||id==MOSS)) score+=5;
                    if(strcmp(autotestView,"bridge")==0&&(id==WOOD||id==WOOD_DARK)) score+=3;
                    if(strcmp(autotestView,"bridge")==0&&(id==WATER||id==WATER_FOAM)) score+=8;
                }
            }
            if(strcmp(autotestView,"forest")==0&&biomeMap[idx]!=BIOME_FOREST) score-=200;
            if(strcmp(autotestView,"portal")==0&&biomeMap[idx]!=BIOME_PORTAL) score-=200;
            if(score>bestScore){bestScore=score;startNode={(float)x,(float)z};autotestSpawnHeight=h;}
        }
        printf("AUTOTEST_VIEW %s cell=%.0f,%.0f score=%d scatter=%d\n",autotestView,startNode.x,startNode.y,bestScore,(int)gScatter.size());
    }

    Material material = LoadMaterialDefault();
    Shader fogShader = LoadShaderFromMemory(FOG_VERTEX_SHADER, FOG_FRAGMENT_SHADER);
    int fogCameraLoc = -1;
    int fogTimeLoc = -1;
    int fogLightCountLoc = -1;   // uniform: numero di luci finte attive
    int fogLightPosLoc = -1;     // uniform: posizioni delle luci (max 16)
    int fogLightColorLoc = -1;   // uniform: colori delle luci
    int fogLightRadiusLoc = -1;  // uniform: raggi delle luci
    if (fogShader.id != 0) {
        material.shader = fogShader;
        fogCameraLoc = GetShaderLocation(fogShader, "cameraPosition");
        fogTimeLoc = GetShaderLocation(fogShader, "time");
        float fogColor[3] = { 92.0f / 255.0f, 62.0f / 255.0f, 128.0f / 255.0f };
        float fogDensity = FOG_DISTANCE_DENSITY;
        float fogTop = FOG_TOP_Y;
        float fogHeightFalloff = FOG_HEIGHT_FALLOFF;
        SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogColor"),
                       fogColor, SHADER_UNIFORM_VEC3);
        SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogDensity"),
                       &fogDensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogTop"),
                       &fogTop, SHADER_UNIFORM_FLOAT);
        SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogHeightFalloff"),
                       &fogHeightFalloff, SHADER_UNIFORM_FLOAT);
        // Uniform delle luci finte (Fase G): fino a 16 luci puntiformi
        fogLightCountLoc  = GetShaderLocation(fogShader, "lightCount");
        fogLightPosLoc    = GetShaderLocation(fogShader, "lightPos[0]");
        fogLightColorLoc  = GetShaderLocation(fogShader, "lightColor[0]");
        fogLightRadiusLoc = GetShaderLocation(fogShader, "lightRadius[0]");
    }

    Shader scatterShader = LoadShaderFromMemory(SCATTER_VERTEX_SHADER, SCATTER_FRAGMENT_SHADER);
    Material scatterMaterial = LoadMaterialDefault();
    if (scatterShader.id != 0) scatterMaterial.shader = scatterShader;
    int scatterTimeLoc = GetShaderLocation(scatterShader, "time");
    int scatterCameraLoc = GetShaderLocation(scatterShader, "cameraPosition");
    // Lente di occlusione circolare (fog + scatter condividono le uniform)
    int fogLensCenterLoc = GetShaderLocation(fogShader, "lensCenterPx");
    int fogLensPlayerLoc = GetShaderLocation(fogShader, "lensPlayerPos");
    int fogLensStrengthLoc = GetShaderLocation(fogShader, "lensStrength");
    int fogLensPassLoc = GetShaderLocation(fogShader, "lensPass");
    int scatterLensCenterLoc = GetShaderLocation(scatterShader, "lensCenterPx");
    int scatterLensPlayerLoc = GetShaderLocation(scatterShader, "lensPlayerPos");
    int scatterLensStrengthLoc = GetShaderLocation(scatterShader, "lensStrength");
    int scatterLensPassLoc = GetShaderLocation(scatterShader, "lensPass");
    float lensStrength = 0.0f; // ammorbidita: niente pop quando entra/esce da un muro
    Shader depthShader = LoadShaderFromMemory(DEPTH_VERTEX_SHADER, DEPTH_FRAGMENT_SHADER);
    Material depthMaterial = LoadMaterialDefault();
    if (depthShader.id != 0) depthMaterial.shader = depthShader;
    RenderTexture2D shadowRT = LoadRenderTexture(512, 512);
    int fogSunLoc = GetShaderLocation(fogShader, "sunDirection");
    int fogShadowMapLoc = GetShaderLocation(fogShader, "shadowMap");
    int fogLightVPLoc = GetShaderLocation(fogShader, "lightVP");
    int fogShadowEnabledLoc = GetShaderLocation(fogShader, "shadowEnabled");
    // Mesh scatter per chunk (solo chunk con istanze)
    std::vector<Mesh> scatterMeshes((size_t)CHUNKS_X * CHUNKS_Z);
    std::vector<int> scatterChunkInstances((size_t)CHUNKS_X * CHUNKS_Z, 0);
    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++)
        scatterMeshes[(size_t)cz*CHUNKS_X+cx] = buildScatterChunkMesh(cx,cz,scatterChunkInstances[(size_t)cz*CHUNKS_X+cx]);
    printf("SCATTER instances=%d\n", (int)gScatter.size());
    // Prop piccoli 1/8: mesh near/far per chunk, template greedy in cache.
    std::vector<SmallChunkMeshes> smallMeshes((size_t)CHUNKS_X * CHUNKS_Z);
    long smallNearVerts=0,smallFarVerts=0,smallNearQuads=0,smallFarQuads=0;
    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++) {
        SmallChunkMeshes& sm=smallMeshes[(size_t)cz*CHUNKS_X+cx];
        buildSmallChunkMeshes(cx,cz,sm);
        smallNearVerts+=sm.nearVertices; smallFarVerts+=sm.farVertices;
        smallNearQuads+=sm.nearQuads; smallFarQuads+=sm.farQuads;
    }
    printf("SMALLPROPS instances=%d anchors=%d near_quads=%ld near_vertices=%ld far_quads=%ld far_vertices=%ld\n",
           (int)gSmallProps.size(),(int)gDetailAnchors.size(),smallNearQuads,smallNearVerts,smallFarQuads,smallFarVerts);
    printf("SMALLPROP_COUNTS");
    for(int v=0;v<SP_VARIANT_COUNT;v++) printf(" %d:%d",v,gSmallPropCounts[v]);
    printf("\n"); fflush(stdout);

    // Personaggio allo spawn: due cubi blu impilati (uno sopra l'altro),
    // grandi come un voxel. position = punto ai piedi, sulla superficie del terreno.
    int spawnCellX = std::clamp((int)startNode.x, 0, WORLD_X - 1);
    int spawnCellZ = std::clamp((int)startNode.y, 0, WORLD_Z - 1);
    int spawnHeight = (autotestSpawnHeight >= 0) ? autotestSpawnHeight
        : std::max(1, heightMap[mapIdx(spawnCellX, spawnCellZ)]);
    spawnHeight = std::max(1, spawnHeight);
    Player player;
    player.position = {
        startNode.x * CUBE_SIZE,
        (float)(spawnHeight + 1) * CUBE_SIZE,
        startNode.y * CUBE_SIZE
    };
    player.velocity = { 0.0f, 0.0f };
    player.yaw = CAMERA_INITIAL_YAW;
    // Stato dungeon istanziato
    bool inDungeon = false;
    int dungeonEntranceIndex = -1;
    Vector3 surfaceReturnPos = player.position;
    float surfaceReturnYaw = player.yaw;
    float transitionFade = 0.0f;
    int dungeonLootCount = 0;
    initGame(seed); loadGame(autotest);
    // Tour gameplay dungeon articolato: percorso camminato continuo (niente
    // teletrasporti), usato per registrare la demo video richiesta.
    const bool articulatedTour = autotest && autotestView &&
        strcmp(autotestView, "articulatedtour") == 0;
    std::vector<Vector2> articulatedPath;
    std::vector<float> articulatedSegmentEnds;
    float articulatedTravel = 0.0f;
    int articulatedPauseFrames = 24; // pausa iniziale allo spawn (frame registrati)
    int articulatedSurfaceHold = 0;
    bool articulatedPathReady = false;
    bool articulatedTourFinished = false;
    const char* articulatedCaption = "Spawn";
    std::vector<Mesh> dungeonMeshes;
    Vector3 lensDemoBase = {0,0,0}; bool lensDemoBaseOk = false; // vista autotest lente
    auto enterDungeon = [&](int entranceIndex) {
        if (entranceIndex < 0 || entranceIndex >= (int)gDungeonEntrances.size()) return;
        surfaceReturnPos = player.position; surfaceReturnYaw = player.yaw;
        dungeonEntranceIndex = entranceIndex;
        int _kind=gDungeonEntrances[entranceIndex].kind; int _lvl=gGame.dungeonLevel[_kind];
        generateDungeon(seed ^ (0xd06e07u + (uint32_t)entranceIndex * 7919u) ^ (uint32_t)(_lvl*104729), _kind);
        spawnDungeonActors(_kind,_lvl,(_lvl%5)==0);
        for (Mesh& m : dungeonMeshes) UnloadMesh(m);
        dungeonMeshes = buildDungeonMeshes();
        inDungeon = true;
        player.position = {gDunSpawn.x * CUBE_SIZE, CUBE_SIZE, gDunSpawn.y * CUBE_SIZE};
        player.velocity = {0,0}; transitionFade = 1.0f;
        printf("DUNGEON_ENTER entrance=%d kind=%d name=%s return=%.1f,%.1f\n", entranceIndex, gDungeonEntrances[entranceIndex].kind, dungeonKindName(gDungeonEntrances[entranceIndex].kind),
               surfaceReturnPos.x / CUBE_SIZE, surfaceReturnPos.z / CUBE_SIZE); fflush(stdout);
    };
    auto exitDungeon = [&]() {
        bool _completed = gGame.objectiveDone || dungeonLootCount>0;
        if(inDungeon) finishDungeonRun(_completed,false,autotest);
        dungeonLootCount=0;
        inDungeon = false; player.position = surfaceReturnPos; player.yaw = surfaceReturnYaw;
        player.velocity = {0,0}; transitionFade = 1.0f;
        printf("DUNGEON_EXIT entrance=%d loot=%d\n", dungeonEntranceIndex, dungeonLootCount); fflush(stdout);
    };
    if (autotest && autotestView && (strcmp(autotestView,"dungeon")==0 || strcmp(autotestView,"dungeonloot")==0 ||
        strcmp(autotestView,"lens")==0 || strcmp(autotestView,"lensforest")==0 ||
        strcmp(autotestView,"lensmountain")==0 || strcmp(autotestView,"lenscastle")==0 ||
        strcmp(autotestView,"lensmove")==0 ||
        strncmp(autotestView,"demo",4)==0 || strcmp(autotestView,"forestdungeon")==0 || strcmp(autotestView,"mountaindungeon")==0 || (strcmp(autotestView,"celestialdungeon")==0||(strcmp(autotestView,"voidcastle")==0||strcmp(autotestView,"voidbridge")==0||strcmp(autotestView,"voidpiazza")==0||strcmp(autotestView,"voidhall")==0||strcmp(autotestView,"articulatedtour")==0)))
        && !gDungeonEntrances.empty()) {
        int wantKind = (strcmp(autotestView,"demotempo")==0)?4:((strcmp(autotestView,"demoboss")==0||strcmp(autotestView,"demoancestral")==0||strcmp(autotestView,"demovoid")==0)?3:((strcmp(autotestView,"forestdungeon")==0||strcmp(autotestView,"lensforest")==0||strcmp(autotestView,"demoforest")==0)?1:((strcmp(autotestView,"mountaindungeon")==0||strcmp(autotestView,"lensmountain")==0||strcmp(autotestView,"demomountain")==0)?2:((strcmp(autotestView,"celestialdungeon")==0||(strcmp(autotestView,"voidcastle")==0||strcmp(autotestView,"voidbridge")==0||strcmp(autotestView,"voidpiazza")==0||strcmp(autotestView,"voidhall")==0||strcmp(autotestView,"articulatedtour")==0||strcmp(autotestView,"lenscastle")==0||strcmp(autotestView,"lensmove")==0))?3:0))));
        int entranceIdx=0;
        for(int i=0;i<(int)gDungeonEntrances.size();i++) if(gDungeonEntrances[i].kind==wantKind) entranceIdx=i;
        player.position = {gDungeonEntrances[entranceIdx].x * CUBE_SIZE,
                           (float)(gDungeonEntrances[entranceIdx].baseY + 2) * CUBE_SIZE,
                           gDungeonEntrances[entranceIdx].z * CUBE_SIZE};
        enterDungeon(entranceIdx);
        if (strncmp(autotestView,"demo",4)==0) {
            if(strcmp(autotestView,"demoboss")==0||strcmp(autotestView,"demoancestral")==0||strcmp(autotestView,"demotour")==0){
                int bossLevel=strcmp(autotestView,"demoancestral")==0?25:5;
                gGame.dungeonLevel[wantKind]=bossLevel; spawnDungeonActors(wantKind,bossLevel,true);
                if(strcmp(autotestView,"demoancestral")==0&&gGame.boss.active)gGame.boss.hp=gGame.boss.maxHp*0.25f;
                player.position={gDunAltar.x*CUBE_SIZE,CUBE_SIZE,(gDunAltar.y+17.0f)*CUBE_SIZE};
                if(gGame.boss.active)gGame.boss.pos={gDunAltar.x*CUBE_SIZE,CUBE_SIZE,gDunAltar.y*CUBE_SIZE};
                gGame.attackTimer=0.3f;
            } else if(strcmp(autotestView,"demogear")==0){ gGame.menu=1; gGame.menuSel=22; gGame.equippedSet=22; for(int i=0;i<7;i++)gGame.owned[22][i]=true; }
            else if(strcmp(autotestView,"demosettings")==0){ gGame.menu=3; gGame.menuSel=3; }
            else if(strcmp(autotestView,"demovillage2")==0){ /* handled below surface */ }
            else if(strcmp(autotestView,"demovillage")==0){ /* handled below surface */ }
            else { // democombat / demotempo: nemici vicini allo spawn
                player.position={gDunSpawn.x*CUBE_SIZE,CUBE_SIZE,gDunSpawn.y*CUBE_SIZE};
                { // Demo: celle camminabili, distanziate tra loro e dal player (niente muri/void)
                    std::vector<Vector3> placed;
                    for(int i=0;i<std::min(8,(int)gGame.enemies.size());i++){
                        gGame.enemies[i].type=i%5; gGame.enemies[i].elite=(i==7);
                        float bestScore=-1; Vector3 best=player.position;
                        for(int dz=-20;dz<=20;dz++)for(int dx=-20;dx<=20;dx++){
                            Vector3 c={player.position.x+dx*CUBE_SIZE,CUBE_SIZE,player.position.z+dz*CUBE_SIZE};
                            float pd=hypotf(c.x-player.position.x,c.z-player.position.z);
                            if(pd<0.17f||pd>0.36f||!dungeonWalkableWorld(c.x,c.z))continue;
                            float minD=pd;
                            for(auto&p:placed)minD=std::min(minD,hypotf(c.x-p.x,c.z-p.z));
                            float score=minD-fabsf(pd-0.25f)*0.35f;
                            if(score>bestScore){bestScore=score;best=c;}
                        }
                        gGame.enemies[i].pos=best; placed.push_back(best);
                    } }
                gGame.attackTimer=0.3f;
            }
        }
        if (wantKind>0 && !articulatedTour && strncmp(autotestView,"demo",4)!=0) player.position = {gDunPool.x*CUBE_SIZE,CUBE_SIZE,(gDunPool.y+8.0f)*CUBE_SIZE};
        if (strcmp(autotestView,"voidbridge")==0) player.position={gDunBridgeSpot.x*CUBE_SIZE,CUBE_SIZE,gDunBridgeSpot.y*CUBE_SIZE};
        if (strcmp(autotestView,"voidpiazza")==0) player.position={(gDunPool.x-7.0f)*CUBE_SIZE,CUBE_SIZE,(gDunPool.y+8.0f)*CUBE_SIZE};
        if (strcmp(autotestView,"voidhall")==0) player.position={(gDunAltar.x-4.0f)*CUBE_SIZE,CUBE_SIZE,(gDunAltar.y+6.0f)*CUBE_SIZE};
        if (strncmp(autotestView,"lens",4)==0) {
            // Cerca cella scavata con colonna alta (>=9) tra camera e player:
            // camera a sud-ovest (yaw 45 gradi), occlusore a offset (-t,+t).
            int bestScore=-1,bestX=(int)gDunSpawn.x,bestZ=(int)gDunSpawn.y;
            for(int z=6;z<DUN_Z-6;z++)for(int x=6;x<DUN_X-6;x++){
                if(!gDunCarved[dunMapIdx(x,z)]||gDunBlocked[dunMapIdx(x,z)])continue;
                bool clear=true;
                for(int dz=-2;dz<=2&&clear;dz++)for(int dx=-2;dx<=2;dx++)
                    if(!gDunCarved[dunMapIdx(x+dx,z+dz)]||gDunBlocked[dunMapIdx(x+dx,z+dz)])clear=false;
                if(!clear)continue;
                int score=0;
                for(int t=3;t<=9;t++){
                    int ox=x-(int)roundf(0.7071f*t),oz=z+(int)roundf(0.7071f*t);
                    int h=0; for(int y=1;y<DUN_Y;y++){uint8_t id=dunGet(ox,y,oz);
                        if(id!=AIR&&id!=WATER&&id!=CLOUD&&id!=CLOUD_SOFT)h=y;}
                    if(h>=9)score+=h-(t-3)*2;
                }
                if(score>bestScore){bestScore=score;bestX=x;bestZ=z;}
            }
            player.position={(bestX+0.5f)*CUBE_SIZE,CUBE_SIZE,(bestZ+0.5f)*CUBE_SIZE};
            lensDemoBase=player.position; lensDemoBaseOk=true;
            printf("AUTOTEST_LENS kind=%d cell=%d,%d score=%d\n",wantKind,bestX,bestZ,bestScore);
            fflush(stdout);
        }
        if (strcmp(autotestView,"dungeonloot")==0) {
            player.position = {gDunVault.x * CUBE_SIZE, CUBE_SIZE, gDunVault.y * CUBE_SIZE};
            if (gDunLoot.size() > 3) { gDunLoot[3].taken = true; dungeonLootCount = 1; }
        }
    }

    if(autotest&&autotestView&&(strcmp(autotestView,"demovillage")==0||strcmp(autotestView,"demovillage2")==0)){
        inDungeon=false; gGame.menu=strcmp(autotestView,"demovillage2")==0?0:2;
        gGame.buildStage=strcmp(autotestView,"demovillage2")==0?19:7;
        gGame.villageLevel=strcmp(autotestView,"demovillage2")==0?5:2; gGame.villageProgress=0.65f;
        if(gDetailVillageSpotOk){ float gy=0; float vx=gDetailVillageSpot.x*CUBE_SIZE,vz=gDetailVillageSpot.y*CUBE_SIZE; groundHeightAtWorld(vx,vz,gy);
            player.position={vx,gy,vz}; surfaceReturnPos=player.position; }
    }
    // Camera isometrica: inclinazione fissa e yaw indipendente dal player.
    // Il movimento e' relativo alla camera, come in un dungeon isometrico;
    // il personaggio ruota verso la direzione in cui si muove.
    float cameraYaw = CAMERA_INITIAL_YAW;
    bool propCloseView = autotest && autotestView &&
        (strncmp(autotestView,"aaa",3)==0 || strcmp(autotestView,"village")==0 || strcmp(autotestView,"grove")==0 ||
         strcmp(autotestView,"ruins")==0 || strcmp(autotestView,"portal")==0 ||
         strcmp(autotestView,"house")==0 || strcmp(autotestView,"stall")==0 ||
         strcmp(autotestView,"well")==0 || strcmp(autotestView,"tent")==0 ||
         strcmp(autotestView,"oven")==0 || strcmp(autotestView,"statue")==0 ||
         strcmp(autotestView,"arch")==0 || strcmp(autotestView,"altar")==0 ||
         strcmp(autotestView,"mine")==0 || strcmp(autotestView,"portalclose")==0 ||
         strcmp(autotestView,"garden")==0 || strcmp(autotestView,"ruinsentrance")==0 || strcmp(autotestView,"dungeontour")==0 || strcmp(autotestView,"biometour")==0 || strcmp(autotestView,"forestentrance")==0 || strcmp(autotestView,"mountainentrance")==0 || strcmp(autotestView,"celestialentrance")==0);
    float cameraDistance = (autotest&&autotestView&&strcmp(autotestView,"demovillage2")==0) ? 4.35f : (autotest&&autotestView&&(strcmp(autotestView,"demoboss")==0||strcmp(autotestView,"demoancestral")==0||strcmp(autotestView,"demotour")==0)) ? 3.05f : (inDungeon ? 1.85f :
        ((autotest && autotestView && strcmp(autotestView, "cave") == 0)
        ? 0.85f : (propCloseView ? ((strcmp(autotestView,"village")==0||strcmp(autotestView,"grove")==0||
                                     strcmp(autotestView,"ruins")==0||strcmp(autotestView,"portal")==0)
                                    ? 2.0f : ((strncmp(autotestView,"aaa",3)==0) ? ((strcmp(autotestView,"aaagiant")==0) ? 3.4f : ((strcmp(autotestView,"aaaisland")==0) ? 2.9f : 2.2f)) : 1.05f)) : CAMERA_INITIAL_DISTANCE)));
    Vector3 cameraTarget = { player.position.x, player.position.y + PLAYER_CUBE_SIZE, player.position.z };
    if (!inDungeon && autotest && autotestView && strcmp(autotestView,"aaaisland")==0 && gIslandOk) {
        cameraTarget = { gIslandSpot.x * CUBE_SIZE, (float)gIslandTopY * CUBE_SIZE, gIslandSpot.y * CUBE_SIZE };
    } else if (!inDungeon && propCloseView && autotestPropSpotOk && strcmp(autotestView,"biometour")!=0 && strcmp(autotestView,"dungeontour")!=0) {
        // Close-up prop: camera centrata sulla prop, player resta in scena
        cameraTarget = { autotestPropSpot.x * CUBE_SIZE,
                         player.position.y + 7.0f * CUBE_SIZE,
                         autotestPropSpot.y * CUBE_SIZE };
    }

    Camera3D camera = { 0 };
    float initialCosPitch = cosf(CAMERA_PITCH);
    camera.position = {
        cameraTarget.x - sinf(cameraYaw) * initialCosPitch * cameraDistance,
        cameraTarget.y + sinf(CAMERA_PITCH) * cameraDistance,
        cameraTarget.z + cosf(cameraYaw) * initialCosPitch * cameraDistance
    };
    camera.target   = cameraTarget;
    camera.up       = { 0.0f, 1.0f, 0.0f };
    camera.fovy     = 34.0f; // prospettiva contenuta, lettura piu' isometrica
    camera.projection = CAMERA_PERSPECTIVE;

    // Finestra di debug separata: scrivo la mappa e avvio debug_view.exe
    // (si trova nella stessa cartella ed esce da sola quando chiudo il gioco).
    writeDebugMapFile();
    writeDebugStateFile(player.position.x, player.position.y, player.position.z, player.yaw);
    if (!autotest) std::system("start \"\" debug_view.exe");
    float debugStateTimer = 0.0f;

    // Pre-costruzione mesh attorno allo spawn: il primo frame deve gia'
    // mostrare il mondo, non buchi che si riempiono per secondi.
    {
        auto preStart = std::chrono::high_resolution_clock::now();
        float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
        int prebuilt = 0;
        for (int cz = 0; cz < CHUNKS_Z; cz++) {
            for (int cx = 0; cx < CHUNKS_X; cx++) {
                float dx = (cx + 0.5f) * chunkWorld - player.position.x;
                float dz = (cz + 0.5f) * chunkWorld - player.position.z;
                if (dx * dx + dz * dz <= (DRAW_DISTANCE + 1.0f) * (DRAW_DISTANCE + 1.0f)) {
                    buildChunkMesh(cx, cz);
                    prebuilt++;
                }
            }
        }
        float preMs = std::chrono::duration<float, std::milli>(
            std::chrono::high_resolution_clock::now() - preStart).count();
        printf("PREBUILD chunks=%d ms=%.0f\n", prebuilt, preMs);
        fflush(stdout);
    }

    // Pool delle particelle VFX (fisso, max 800) e appoggio per le distanze luci
    initParticleSystem(seed);
    std::vector<float> lightDist2;

    // Target camera e altezza visiva ammorbiditi: senza, ogni gradino di un
    // voxel faceva saltare l'intero mondo in verticale.
    Vector3 smoothedTarget = cameraTarget;
    float playerVisualY = player.position.y;
    int drawnChunksLastFrame = 0;
    long drawnVerticesLastFrame = 0;

    // Ciclo principale del gioco
    int autotestFrame = 0;
    double autotestFrameMsTotal = 0.0;
    double autotestFrameMsMax = 0.0;
    auto autotestLastTick = std::chrono::high_resolution_clock::now();
    while (!WindowShouldClose()) {
        float dt = GetFrameTime(); // tempo trascorso dall'ultimo frame (secondi)
        gFrameMsAvg=gFrameMsAvg*0.95f+dt*1000.0f*0.05f;
        if(gHitStop>0){ gHitStop-=dt; dt*=0.12f; } // hitstop Minecraft Dungeons
        gShake=std::max(0.0f,gShake-dt*3.2f);
        if (autotest) {
            auto nowTick = std::chrono::high_resolution_clock::now();
            double frameMs = std::chrono::duration<double, std::milli>(nowTick - autotestLastTick).count();
            autotestLastTick = nowTick;
            if (autotestFrame > 5) { // scarta i primi frame (caricamento mesh)
                autotestFrameMsTotal += frameMs;
                autotestFrameMsMax = std::max(autotestFrameMsMax, frameMs);
            }
            // Tour video: ogni frame renderizzato vale 3 frame di gioco,
            // cosi' si registra ogni frame senza renderizzare frame scartati.
            dt = articulatedTour ? 3.0f / 60.0f : 1.0f / 60.0f;
        } else {
            // Clamp dt: un frame lento non deve far saltare player e camera
            dt = std::min(dt, 1.0f / 30.0f);
        }

        // Ambiente AAA: ciclo lento se non preset; F2 ora, F3 meteo, F4 stagione
        if (!gEnv.preset && !autotest) {
            gEnv.dayT = fmodf(gEnv.dayT + dt / 300.0f, 1.0f); // ciclo 5 minuti
            gEnv.windAngle += dt * 0.004f;
            gEnv.windStrength = 0.8f + 0.45f * (0.5f + 0.5f * sinf((float)GetTime() * 0.05f));
            if (gEnv.weather == 3) gEnv.windStrength *= 1.5f;
        }
        if (IsKeyPressed(KEY_F2)) { const float hrs[4]={0.02f,0.25f,0.50f,0.75f}; int cur=0; for(int i=0;i<4;i++) if(fabsf(gEnv.dayT-hrs[i])<0.06f) cur=i; gEnv.dayT=hrs[(cur+1)%4]; gEnv.preset=true; }
        if (IsKeyPressed(KEY_F3)) { gEnv.weather=(gEnv.weather+1)%4; gEnv.preset=true; }
        if (IsKeyPressed(KEY_F4)) { gEnv.season=(gEnv.season+1)%4; gEnv.preset=true; }
        // F1: passa dai colori artistici ai colori tecnici (rosso/verde/giallo) e viceversa
        if (IsKeyPressed(KEY_F1)) {
            gDebugZoneColors = !gDebugZoneColors;
            for (auto& ch : chunks) ch.isDirty = true; // ricostruisce le mesh con gli altri colori
        }

        // --- Input del controller Xbox ---
        // Nota: simple-xpad e' solo per Linux (/dev/input). Su Windows uso
        // l'API gamepad di raylib (XInput), che legge lo stesso controller Xbox.
        float leftX = 0.0f, leftY = 0.0f, rightX = 0.0f;
        if (IsGamepadAvailable(0)) {
            leftX  = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X);
            leftY  = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y);
            rightX = GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_X);
        }

        // Applico la zona morta e riporto il valore restante nell'intervallo 0..1
        auto applyDeadzone = [](float value, float deadzone) {
            if (fabsf(value) < deadzone) return 0.0f;
            float sign = (value > 0.0f) ? 1.0f : -1.0f;
            return sign * (fabsf(value) - deadzone) / (1.0f - deadzone);
        };
        leftX  = applyDeadzone(leftX,  MOVE_STICK_DEADZONE);
        leftY  = applyDeadzone(leftY,  MOVE_STICK_DEADZONE);
        rightX = applyDeadzone(rightX, CAMERA_STICK_DEADZONE);
        // Curva analogica Xbox: preciso vicino al centro, pieno a fondo corsa.
        auto analogCurve=[](float v){ return v*(0.72f+0.28f*fabsf(v)); };
        leftX=analogCurve(leftX); leftY=analogCurve(leftY); rightX=analogCurve(rightX);

        // Tastiera come alternativa al controller: WASD/frecce e Q/E.
        if (IsKeyDown(KEY_A) || IsKeyDown(KEY_LEFT))  leftX -= 1.0f;
        if (IsKeyDown(KEY_D) || IsKeyDown(KEY_RIGHT)) leftX += 1.0f;
        if (IsKeyDown(KEY_W) || IsKeyDown(KEY_UP))    leftY -= 1.0f;
        if (IsKeyDown(KEY_S) || IsKeyDown(KEY_DOWN))  leftY += 1.0f;
        if (IsKeyDown(KEY_Q)) rightX -= 1.0f;
        if (IsKeyDown(KEY_E)) rightX += 1.0f;
        leftX = std::clamp(leftX, -1.0f, 1.0f);
        leftY = std::clamp(leftY, -1.0f, 1.0f);
        rightX = std::clamp(rightX, -1.0f, 1.0f);

        // Autotest: avanti con leggera curva e rotazione camera, come un
        // giocatore che esplora. Stesso input in ogni confronto prima/dopo.
        if (autotest && autotestView && (propCloseView || strcmp(autotestView, "cave") == 0 || strcmp(autotestView, "grove") == 0 || strcmp(autotestView, "ruins") == 0 || strcmp(autotestView, "bridge") == 0 || strcmp(autotestView, "water") == 0 || strcmp(autotestView, "village") == 0 || strcmp(autotestView, "portal") == 0 || strcmp(autotestView, "edge") == 0 || strcmp(autotestView,"ruinsentrance")==0 || strcmp(autotestView,"dungeontour")==0 || strcmp(autotestView,"biometour")==0 || strcmp(autotestView,"forestentrance")==0 || strcmp(autotestView,"mountainentrance")==0 || strcmp(autotestView,"celestialentrance")==0 || strncmp(autotestView,"aaa",3)==0 || strncmp(autotestView,"demo",4)==0 || strcmp(autotestView,"dungeon")==0 || strcmp(autotestView,"dungeonloot")==0 || strncmp(autotestView,"lens",4)==0 || strcmp(autotestView,"forestdungeon")==0 || strcmp(autotestView,"mountaindungeon")==0 || (strcmp(autotestView,"celestialdungeon")==0||(strcmp(autotestView,"voidcastle")==0||strcmp(autotestView,"voidbridge")==0||strcmp(autotestView,"voidpiazza")==0||strcmp(autotestView,"voidhall")==0||strcmp(autotestView,"articulatedtour")==0)))) {
            leftX = 0.0f; leftY = 0.0f; rightX = 0.0f; // viste spot: fermo, animano acqua/vento
        } else if (autotest) {
            // Giro circolare attorno allo spawn: resta nella zona leggibile
            // invece di camminare dritto contro montagne e void.
            float t = (float)autotestFrame / 60.0f;
            float phase = fmodf(t, 4.8f);
            if (phase < 1.2f)      { leftY = -1.0f; leftX = 0.0f; }
            else if (phase < 2.4f) { leftY = 0.0f;  leftX = 1.0f; }
            else if (phase < 3.6f) { leftY = 1.0f;  leftX = 0.0f; }
            else                   { leftY = 0.0f;  leftX = -1.0f; }
            rightX = 0.0f;
        }

        // Stick destro / Q-E: ruota la camera, non il personaggio.
        cameraYaw += rightX * CAMERA_TURN_SPEED * dt;

        // D-pad SU avvicina la camera, D-pad GIU' la allontana (entro i limiti)
        float zoomInput = 0.0f;
        if (IsGamepadButtonDown(0, GAMEPAD_BUTTON_LEFT_FACE_UP))   zoomInput += 1.0f;
        if (IsGamepadButtonDown(0, GAMEPAD_BUTTON_LEFT_FACE_DOWN)) zoomInput -= 1.0f;
        float minCameraDistance = (autotest && autotestView && strcmp(autotestView, "cave") == 0)
            ? 0.85f : (propCloseView ? 1.05f : CAMERA_MIN_DISTANCE);
        cameraDistance = std::clamp(cameraDistance - zoomInput * CAMERA_ZOOM_SPEED * dt,
                                    minCameraDistance, CAMERA_MAX_DISTANCE);

        // Interazioni dungeon: F entra/esce, apre porta, raccoglie loot.
        const char* interactPrompt = nullptr;
        if (!inDungeon) {
            for (int i = 0; i < (int)gDungeonEntrances.size(); i++) {
                float dx = player.position.x / CUBE_SIZE - gDungeonEntrances[i].x;
                float dz = player.position.z / CUBE_SIZE - gDungeonEntrances[i].z;
                if (dx*dx + dz*dz < 13.0f*13.0f) {
                    static char promptBuf[96];
                    snprintf(promptBuf,sizeof(promptBuf),"F: entra - %s",dungeonKindName(gDungeonEntrances[i].kind));
                    interactPrompt = promptBuf;
                    if (IsKeyPressed(KEY_F)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_DOWN)) { enterDungeon(i); smoothedTarget = player.position; playerVisualY = player.position.y; }
                    break;
                }
            }
        } else {
            float pcx = player.position.x / CUBE_SIZE, pcz = player.position.z / CUBE_SIZE;
            float dexit = hypotf(pcx - gDunExit.x, pcz - gDunExit.y);
            float ddoor = hypotf(pcx - gDunDoorX, pcz - gDunDoorZ);
            if (dexit < 8.0f) {
                interactPrompt = "F: torna in superficie";
                if (IsKeyPressed(KEY_F)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_DOWN)) { exitDungeon(); smoothedTarget = player.position; playerVisualY = player.position.y; }
            } else if (!gDunDoorOpen && ddoor < 7.0f) {
                interactPrompt = "F: apri la porta del tesoro";
                if (IsKeyPressed(KEY_F)) {
                    openDungeonDoor();
                    for (Mesh& m : dungeonMeshes) UnloadMesh(m);
                    dungeonMeshes = buildDungeonMeshes();
                    printf("DUNGEON_DOOR_OPEN\n"); fflush(stdout);
                }
            } else {
                for (auto& loot : gDunLoot) if (!loot.taken && hypotf(pcx-loot.x,pcz-loot.z)<6.0f) {
                    interactPrompt = "F: apri la cassa";
                    if (IsKeyPressed(KEY_F)||gameButton(GAMEPAD_BUTTON_RIGHT_FACE_DOWN)) { loot.taken=true; dungeonLootCount++;
                        gGame.runGold+=60+gGame.dungeonLevel[gGame.currentKind]*15; gGame.runMaterials[gameRand()%6]+=2;
                        awardGearPiece((gGame.currentKind*6+dungeonLootCount)%30,gameRand()%7,true);
                        burstParticles(player.position,Color{255,214,110,255},48,0.55f,0.012f,1.1f,PART_LOOT);
                        ringParticles(player.position,Color{255,214,110,255},24,0.08f,0.011f);
                        if(dungeonLootCount>=2)gGame.objectiveDone=true;
                        printf("DUNGEON_LOOT count=%d\n", dungeonLootCount); fflush(stdout); }
                    break;
                }
            }
        }
        {
            bool nearVillage=false;
            if(!inDungeon&&gDetailVillageSpotOk){float dx=player.position.x/CUBE_SIZE-gDetailVillageSpot.x,dz=player.position.z/CUBE_SIZE-gDetailVillageSpot.y;nearVillage=dx*dx+dz*dz<82*82;}
            if(autotest&&autotestView&&strcmp(autotestView,"demotour")==0){
                if(autotestFrame==70){gGame.menu=1;gGame.menuSel=17;}
                if(autotestFrame==130){gGame.menu=0;playerAttack(player.position,player.yaw,true);}
                if(autotestFrame==190){gGame.active=(gGame.active+1)%4;gameMessage("Switch Piano Maestro: %s",HERO_DEFS[gGame.active].name);}
                if(autotestFrame==250&&gGame.boss.active){gGame.boss.hp=gGame.boss.maxHp*0.25f;}
            }
            if(autotest&&autotestView&&strncmp(autotestView,"demo",4)==0&&inDungeon&&(autotestFrame==30||autotestFrame==36)) playerAttack(player.position,player.yaw,autotestFrame==36);
            updateGame(dt,player.position,player.yaw,inDungeon,nearVillage,autotest);
            updateAudioGame(inDungeon,gGame.boss.active&&gGame.boss.alive);
            if(gGame.menu!=0){leftX=0;leftY=0;rightX=0;}
            if(gGame.playerDead){ gGame.playerDead=false; finishDungeonRun(false,true,autotest); dungeonLootCount=0; inDungeon=false; player.position=surfaceReturnPos; player.velocity={0,0}; smoothedTarget=player.position; playerVisualY=player.position.y; }
        }
        // Tour biomi: superficie/ingresso/interno per forestale, montano, celeste.
        if (autotest && autotestView && strcmp(autotestView,"biometour")==0) {
            auto entranceOfKind=[&](int kind){int idx=-1;for(int i=0;i<(int)gDungeonEntrances.size();i++)if(gDungeonEntrances[i].kind==kind)idx=i;return idx;};
            auto goEntrance=[&](int kind){int idx=entranceOfKind(kind);if(idx<0)return;
                player.position={gDungeonEntrances[idx].x*CUBE_SIZE,(float)(gDungeonEntrances[idx].baseY+2)*CUBE_SIZE,gDungeonEntrances[idx].z*CUBE_SIZE};
                smoothedTarget=player.position;playerVisualY=player.position.y;};
            auto goInside=[&](int kind){int idx=entranceOfKind(kind);if(idx<0)return;goEntrance(kind);enterDungeon(idx);
                player.position={gDunPool.x*CUBE_SIZE,CUBE_SIZE,(gDunPool.y+8.0f)*CUBE_SIZE};smoothedTarget=player.position;playerVisualY=player.position.y;};
            if(autotestFrame==10&&!inDungeon) goEntrance(1);
            else if(autotestFrame==55&&!inDungeon) goInside(1);
            else if(autotestFrame==115&&inDungeon){exitDungeon();goEntrance(2);smoothedTarget=player.position;playerVisualY=player.position.y;}
            else if(autotestFrame==160&&!inDungeon) goInside(2);
            else if(autotestFrame==220&&inDungeon){exitDungeon();goEntrance(3);smoothedTarget=player.position;playerVisualY=player.position.y;}
            else if(autotestFrame==265&&!inDungeon) goInside(3);
            else if(autotestFrame==325&&inDungeon){exitDungeon();smoothedTarget=player.position;playerVisualY=player.position.y;}
        }
        // Demo lente in movimento: player oscilla dietro l'occlusore.
        if (autotest && autotestView && strcmp(autotestView,"lensmove")==0 && inDungeon && lensDemoBaseOk) {
            float off = sinf((float)autotestFrame * 0.045f) * 4.0f * CUBE_SIZE;
            Vector3 np = {lensDemoBase.x + off * 0.7071f, CUBE_SIZE, lensDemoBase.z + off * 0.7071f};
            if (dungeonWalkableWorld(np.x, np.z)) player.position = np;
            player.velocity = {0,0};
        }
        // Tour autotest: superficie -> ingresso -> dungeon -> tesoro -> ritorno.
        if (autotest && autotestView && strcmp(autotestView,"dungeontour")==0 && !gDungeonEntrances.empty()) {
            if (autotestFrame == 30 && !inDungeon) {
                player.position = {gDungeonEntrances[0].x*CUBE_SIZE,(float)(gDungeonEntrances[0].baseY+2)*CUBE_SIZE,gDungeonEntrances[0].z*CUBE_SIZE};
                enterDungeon(0); smoothedTarget=player.position; playerVisualY=player.position.y;
            } else if (autotestFrame == 90 && inDungeon) {
                player.position = {gDunPool.x*CUBE_SIZE,CUBE_SIZE,(gDunPool.y+8.0f)*CUBE_SIZE};
                smoothedTarget=player.position; playerVisualY=player.position.y;
            } else if (autotestFrame == 150 && inDungeon) {
                // Simula F sulla porta del tesoro, poi entra e raccoglie una cassa.
                openDungeonDoor();
                for (Mesh& m : dungeonMeshes) UnloadMesh(m);
                dungeonMeshes = buildDungeonMeshes();
                printf("DUNGEON_DOOR_OPEN\n"); fflush(stdout);
                player.position = {gDunVault.x*CUBE_SIZE,CUBE_SIZE,gDunVault.y*CUBE_SIZE};
                if (gDunLoot.size() > 3 && !gDunLoot[3].taken) {
                    gDunLoot[3].taken = true; dungeonLootCount++;
                    printf("DUNGEON_LOOT count=%d\n", dungeonLootCount); fflush(stdout);
                }
                smoothedTarget=player.position; playerVisualY=player.position.y;
            } else if (autotestFrame == 240 && inDungeon) {
                exitDungeon(); smoothedTarget=player.position; playerVisualY=player.position.y;
            }
        }

        // Tour gameplay articolato: spawn -> altare -> tesoro/loot -> uscita,
        // camminando davvero lungo corridoi e stanze (pathfinding con
        // clearance dai muri, camera e minimappa seguono il player).
        if (articulatedTour && inDungeon && !articulatedPathReady) {
            auto isDoorCell = [&](int x, int z) {
                return gDunDoorHorizontal
                    ? (z == gDunDoorZ && abs(x - gDunDoorX) <= gDunDoorSpan / 2)
                    : (x == gDunDoorX && abs(z - gDunDoorZ) <= gDunDoorSpan / 2);
            };
            auto walkCell = [&](int x, int z) {
                if (x < 1 || x >= DUN_X - 1 || z < 1 || z >= DUN_Z - 1) return false;
                size_t i = dunMapIdx(x, z);
                return gDunCarved[i] && (!gDunBlocked[i] || isDoorCell(x, z));
            };
            auto nearestWalk = [&](float tx, float tz) {
                std::pair<int,int> best{(int)tx, (int)tz};
                float bestScore = 1e30f;
                for (int z = 1; z < DUN_Z - 1; z++) for (int x = 1; x < DUN_X - 1; x++) {
                    if (!walkCell(x, z)) continue;
                    float dx = x - tx, dz = z - tz;
                    float score = dx * dx + dz * dz;
                    if (score < bestScore) { bestScore = score; best = {x, z}; }
                }
                return best;
            };
            auto findPath = [&](std::pair<int,int> start, std::pair<int,int> goal) {
                const float INF = 1e30f;
                std::vector<float> dist((size_t)DUN_X * DUN_Z, INF);
                std::vector<int> parent((size_t)DUN_X * DUN_Z, -1);
                using Node = std::tuple<float,float,int,int>; // f, g, x, z
                std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
                dist[dunMapIdx(start.first, start.second)] = 0.0f;
                pq.push({0.0f, 0.0f, start.first, start.second});
                const int dirs[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
                while (!pq.empty()) {
                    auto [fScore, cost, x, z] = pq.top(); pq.pop(); (void)fScore;
                    if (cost > dist[dunMapIdx(x, z)] + 0.001f) continue;
                    if (x == goal.first && z == goal.second) break;
                    for (auto& d : dirs) {
                        int nx = x + d[0], nz = z + d[1];
                        if (!walkCell(nx, nz)) continue;
                        // Penalita' vicino a muri/props: il percorso resta
                        // al centro dei corridoi invece di rasentare i bordi.
                        float penalty = 0.0f;
                        for (int dz = -2; dz <= 2; dz++) for (int dx = -2; dx <= 2; dx++) {
                            if (dx == 0 && dz == 0) continue;
                            if (!walkCell(nx + dx, nz + dz)) {
                                int ad = std::max(abs(dx), abs(dz));
                                penalty += (ad == 1 ? 0.42f : 0.07f);
                            }
                        }
                        float nd = cost + 1.0f + penalty;
                        size_t ni = dunMapIdx(nx, nz);
                        if (nd < dist[ni]) {
                            dist[ni] = nd;
                            parent[ni] = (int)dunMapIdx(x, z);
                            float h = (float)(abs(goal.first - nx) + abs(goal.second - nz));
                            pq.push({nd + h, nd, nx, nz});
                        }
                    }
                }
                std::vector<Vector2> cells;
                if (dist[dunMapIdx(goal.first, goal.second)] >= INF * 0.5f) return cells;
                int cur = (int)dunMapIdx(goal.first, goal.second);
                while (cur >= 0) {
                    cells.push_back({(float)(cur / DUN_Z), (float)(cur % DUN_Z)});
                    if (cur == (int)dunMapIdx(start.first, start.second)) break;
                    cur = parent[(size_t)cur];
                }
                std::reverse(cells.begin(), cells.end());
                // Scorciatoie in linea retta dove c'e' clearance: niente
                // zig-zag cella per cella dentro stanze e corridoi larghi.
                std::vector<Vector2> smooth;
                if (!cells.empty()) {
                    smooth.push_back(cells.front());
                    size_t i = 0;
                    while (i + 1 < cells.size()) {
                        size_t far = i + 1;
                        size_t limit = std::min(cells.size() - 1, i + 90);
                        for (size_t j = limit; j > i + 1; j--) {
                            float ax = cells[i].x, az = cells[i].y;
                            float bx = cells[j].x, bz = cells[j].y;
                            float len = hypotf(bx - ax, bz - az);
                            int steps = std::max(1, (int)ceilf(len * 2.0f));
                            bool clear = true;
                            for (int st = 0; st <= steps && clear; st++) {
                                float t = (float)st / (float)steps;
                                int cx = (int)lroundf(ax + (bx - ax) * t);
                                int cz = (int)lroundf(az + (bz - az) * t);
                                for (int dz = -1; dz <= 1 && clear; dz++)
                                    for (int dx = -1; dx <= 1; dx++)
                                        if (!walkCell(cx + dx, cz + dz)) clear = false;
                            }
                            if (clear) { far = j; break; }
                        }
                        smooth.push_back(cells[far]);
                        i = far;
                    }
                }
                return smooth;
            };
            auto appendSegment = [&](std::pair<int,int> from, std::pair<int,int> to) {
                auto seg = findPath(from, to);
                for (size_t i = 0; i < seg.size(); i++) {
                    if (i == 0 && !articulatedPath.empty()) continue;
                    articulatedPath.push_back(seg[i]);
                }
                float total = 0.0f;
                for (size_t i = 1; i < articulatedPath.size(); i++)
                    total += hypotf(articulatedPath[i].x - articulatedPath[i-1].x,
                                    articulatedPath[i].y - articulatedPath[i-1].y);
                articulatedSegmentEnds.push_back(total);
                return seg.empty() ? from : std::pair<int,int>{(int)seg.back().x, (int)seg.back().y};
            };
            auto spawnCell = nearestWalk(gDunSpawn.x, gDunSpawn.y);
            auto altarCell = nearestWalk(gDunAltar.x, gDunAltar.y);
            auto vaultCell = nearestWalk(gDunVault.x, gDunVault.y);
            auto exitCell = nearestWalk(gDunExit.x, gDunExit.y);
            // Cassa del tesoro: la loot piu' vicina al centro del vault.
            std::pair<int,int> lootCell = vaultCell;
            float bestLoot = 1e30f;
            for (auto& loot : gDunLoot) {
                float dx = loot.x - gDunVault.x, dz = loot.z - gDunVault.y;
                float d = dx * dx + dz * dz;
                if (d < bestLoot) { bestLoot = d; lootCell = nearestWalk((float)loot.x, (float)loot.z); }
            }
            auto cur = spawnCell;
            cur = appendSegment(cur, altarCell);
            cur = appendSegment(cur, vaultCell);
            cur = appendSegment(cur, lootCell);
            cur = appendSegment(cur, exitCell);
            articulatedPathReady = articulatedPath.size() > 1;
            printf("ARTICULATED_TOUR points=%d segments=%d length_cells=%.0f altar=%.0f vault=%.0f loot=%.0f exit=%.0f\n",
                   (int)articulatedPath.size(), (int)articulatedSegmentEnds.size(),
                   articulatedSegmentEnds.empty() ? 0.0f : articulatedSegmentEnds.back(),
                   articulatedSegmentEnds.size() > 0 ? articulatedSegmentEnds[0] : 0.0f,
                   articulatedSegmentEnds.size() > 1 ? articulatedSegmentEnds[1] : 0.0f,
                   articulatedSegmentEnds.size() > 2 ? articulatedSegmentEnds[2] : 0.0f,
                   articulatedSegmentEnds.size() > 3 ? articulatedSegmentEnds[3] : 0.0f);
            fflush(stdout);
        }
        if (articulatedTour && inDungeon && articulatedPathReady) {
            player.velocity = {0, 0};
            float totalLen = articulatedSegmentEnds.back();
            if (articulatedPauseFrames > 0) {
                articulatedPauseFrames--;
            } else if (articulatedTravel < totalLen) {
                float nextTravel = std::min(totalLen, articulatedTravel + 1.74f); // 34,8 celle/s nel video a 20 fps
                // Pausa breve a fine segmento (altare, tesoro, loot).
                for (size_t si = 0; si + 1 < articulatedSegmentEnds.size(); si++) {
                    float end = articulatedSegmentEnds[si];
                    if (articulatedTravel < end && nextTravel >= end) {
                        nextTravel = end;
                        articulatedPauseFrames = 18;
                        break;
                    }
                }
                articulatedTravel = nextTravel;
            }
            // Posizione sul percorso alla distanza percorsa.
            float acc = 0.0f;
            Vector2 pos = articulatedPath.front();
            Vector2 dir{0, 1};
            for (size_t i = 1; i < articulatedPath.size(); i++) {
                float segLen = hypotf(articulatedPath[i].x - articulatedPath[i-1].x,
                                      articulatedPath[i].y - articulatedPath[i-1].y);
                if (articulatedTravel <= acc + segLen || i + 1 == articulatedPath.size()) {
                    float t = segLen > 0.001f
                        ? std::clamp((articulatedTravel - acc) / segLen, 0.0f, 1.0f) : 0.0f;
                    pos = {articulatedPath[i-1].x + (articulatedPath[i].x - articulatedPath[i-1].x) * t,
                           articulatedPath[i-1].y + (articulatedPath[i].y - articulatedPath[i-1].y) * t};
                    if (segLen > 0.001f)
                        dir = {(articulatedPath[i].x - articulatedPath[i-1].x) / segLen,
                               (articulatedPath[i].y - articulatedPath[i-1].y) / segLen};
                    break;
                }
                acc += segLen;
            }
            player.position = {pos.x * CUBE_SIZE, CUBE_SIZE, pos.y * CUBE_SIZE};
            float desiredYaw = atan2f(dir.x, -dir.y);
            float yawDiff = desiredYaw - player.yaw;
            while (yawDiff > 3.14159265f) yawDiff -= 6.2831853f;
            while (yawDiff < -3.14159265f) yawDiff += 6.2831853f;
            player.yaw += yawDiff * (1.0f - expf(-8.0f * dt));
            int segment = 0;
            while (segment + 1 < (int)articulatedSegmentEnds.size() &&
                   articulatedTravel >= articulatedSegmentEnds[(size_t)segment]) segment++;
            articulatedCaption = segment == 0 ? "Spawn: corridoi lunghi, stanze L/T/croce"
                : (segment == 1 ? "Altare: verso il tesoro"
                : (segment == 2 ? "Tesoro: apri la cassa" : "Ritorno all'uscita"));
            // Porta del tesoro e loot come con F, quando il player arriva.
            if (!gDunDoorOpen && hypotf(pos.x - gDunDoorX, pos.y - gDunDoorZ) < 7.0f) {
                openDungeonDoor();
                for (Mesh& m : dungeonMeshes) UnloadMesh(m);
                dungeonMeshes = buildDungeonMeshes();
                printf("DUNGEON_DOOR_OPEN\n"); fflush(stdout);
            }
            for (auto& loot : gDunLoot) {
                if (!loot.taken && hypotf(pos.x - loot.x, pos.y - loot.z) < 5.5f) {
                    loot.taken = true; dungeonLootCount++;
                    printf("DUNGEON_LOOT count=%d\n", dungeonLootCount); fflush(stdout);
                }
            }
            if (articulatedTravel >= totalLen && articulatedPauseFrames <= 0) {
                exitDungeon();
                smoothedTarget = player.position; playerVisualY = player.position.y;
                articulatedCaption = "Ritorno in superficie";
                articulatedSurfaceHold = 40;
            }
        } else if (articulatedTour && !inDungeon && articulatedPathReady) {
            player.velocity = {0, 0};
            if (articulatedSurfaceHold > 0) articulatedSurfaceHold--;
            else articulatedTourFinished = true;
        }
        transitionFade = std::max(0.0f, transitionFade - dt * 1.8f);

        // --- Movimento relativo alla camera isometrica ---
        float forwardX = sinf(cameraYaw);
        float forwardZ = -cosf(cameraYaw);
        float rightDirX = cosf(cameraYaw);
        float rightDirZ = sinf(cameraYaw);

        // Stick sinistro: Y su = avanti, Y giu' = indietro, X = passo laterale
        float forwardInput = -leftY;
        float strafeInput = leftX;
        Vector2 targetVelocity = {
            (forwardX * forwardInput + rightDirX * strafeInput) * PLAYER_MOVE_SPEED,
            (forwardZ * forwardInput + rightDirZ * strafeInput) * PLAYER_MOVE_SPEED
        };
        // Limito la velocita' massima anche in diagonale
        if(gGame.rollTimer>0){targetVelocity.x*=1.9f;targetVelocity.y*=1.9f;}
        if(gGame.slowTimer>0){targetVelocity.x*=0.55f;targetVelocity.y*=0.55f;}
        float targetSpeed = hypotf(targetVelocity.x, targetVelocity.y);
        float _maxSpeed=PLAYER_MOVE_SPEED*(gGame.rollTimer>0?1.9f:1.0f)*HERO_DEFS[gGame.active].spd*(gGame.slowTimer>0?0.55f:1.0f)*((inDungeon&&gGame.currentKind==4&&gGame.tempoPhase==1)?1.35f:1.0f);
        if (targetSpeed > _maxSpeed) {
            targetVelocity.x *= _maxSpeed / targetSpeed;
            targetVelocity.y *= _maxSpeed / targetSpeed;
        }
        // Accelerazione morbida verso la velocita' desiderata (e frenata morbida)
        float accelBlend = 1.0f - expf(-PLAYER_ACCEL_RATE * dt);
        player.velocity.x += (targetVelocity.x - player.velocity.x) * accelBlend;
        player.velocity.y += (targetVelocity.y - player.velocity.y) * accelBlend;

        // Il player ruota verso la velocita' desiderata, con il percorso
        // angolare piu' corto.
        if (targetSpeed > 0.1f) {
            float desiredYaw = atan2f(targetVelocity.x, -targetVelocity.y);
            float yawDiff = desiredYaw - player.yaw;
            while (yawDiff > 3.14159265f) yawDiff -= 6.2831853f;
            while (yawDiff < -3.14159265f) yawDiff += 6.2831853f;
            float turnBlend = 1.0f - expf(-PLAYER_TURN_SPEED * 3.0f * dt);
            player.yaw += yawDiff * turnBlend;
        }

        float moveStepX = player.velocity.x * dt;
        float moveStepZ = player.velocity.y * dt;

        // Sottopassi: a 60 FPS il player puo' attraversare piu' di una cella.
        // Controllare solo il punto finale gli permetterebbe di saltare la
        // prima cella gialla o un gradino ripido.
        int moveSubsteps = std::max(1, (int)ceilf(
            std::max(fabsf(moveStepX), fabsf(moveStepZ)) / (CUBE_SIZE * 0.35f)));
        float subStepX = moveStepX / (float)moveSubsteps;
        float subStepZ = moveStepZ / (float)moveSubsteps;

        auto canStepTo = [&](float worldX, float worldZ) {
            if (inDungeon) return dungeonWalkableWorld(worldX, worldZ);
            int currentHeight = cellHeightAtWorld(player.position.x, player.position.z);
            int newHeight = cellHeightAtWorld(worldX, worldZ);
            if (newHeight < 0) return false; // void
            if (newHeight - currentHeight > PLAYER_MAX_STEP_UP) return false;

            // Il giallo e' una barriera esplicita: ci si ferma al suo inizio,
            // anche dove il primo tratto sarebbe ancora scalabile. Se per
            // qualche motivo il player e' gia' sul giallo, puo' uscirne.
            uint8_t currentTop = topBlockAtWorld(player.position.x, player.position.z);
            uint8_t newTop = topBlockAtWorld(worldX, worldZ);
            if (newTop == PEAK && currentTop != PEAK) return false;
            return true;
        };

        for (int step = 0; step < moveSubsteps; step++) {
            if (subStepX != 0.0f) {
                float newX = player.position.x + subStepX;
                if (canStepTo(newX, player.position.z)) {
                    player.position.x = newX;
                } else {
                    player.velocity.x = 0.0f;
                    subStepX = 0.0f;
                }
            }
            if (subStepZ != 0.0f) {
                float newZ = player.position.z + subStepZ;
                if (canStepTo(player.position.x, newZ)) {
                    player.position.z = newZ;
                } else {
                    player.velocity.y = 0.0f;
                    subStepZ = 0.0f;
                }
            }
        }

        // Il personaggio segue l'altezza del terreno nel punto in cui si trova
        float groundY = player.position.y;
        bool caveView = autotest && autotestView && strcmp(autotestView, "cave") == 0;
        if (inDungeon) player.position.y = CUBE_SIZE;
        else if (!caveView && groundHeightAtWorld(player.position.x, player.position.z, groundY)) {
            player.position.y = groundY;
        }

        // --- Camera isometrica centrata sul personaggio (ammorbidita) ---
        // Altezza visiva del player: segue il terreno senza scatti di un voxel
        float visualBlend = 1.0f - expf(-14.0f * dt);
        playerVisualY += (player.position.y - playerVisualY) * visualBlend;
        if (fabsf(player.position.y - playerVisualY) > 0.25f) playerVisualY = player.position.y;

        cameraTarget = { player.position.x, playerVisualY + PLAYER_CUBE_SIZE, player.position.z };
        if (!inDungeon && autotest && autotestView && strcmp(autotestView,"aaaisland")==0 && gIslandOk) {
            cameraTarget = { gIslandSpot.x * CUBE_SIZE, (float)gIslandTopY * CUBE_SIZE, gIslandSpot.y * CUBE_SIZE };
        } else if (!inDungeon && propCloseView && autotestPropSpotOk && strcmp(autotestView,"biometour")!=0 && strcmp(autotestView,"dungeontour")!=0) {
            float ty = player.position.y + 7.0f * CUBE_SIZE;
            if (strcmp(autotestView,"aaagiant")==0) ty += 10.0f * CUBE_SIZE;
            
            cameraTarget = { autotestPropSpot.x * CUBE_SIZE, ty, autotestPropSpot.y * CUBE_SIZE };
        }
        float targetBlendXZ = 1.0f - expf(-10.0f * dt);
        float targetBlendY  = 1.0f - expf(-6.0f * dt);
        smoothedTarget.x += (cameraTarget.x - smoothedTarget.x) * targetBlendXZ;
        smoothedTarget.z += (cameraTarget.z - smoothedTarget.z) * targetBlendXZ;
        smoothedTarget.y += (cameraTarget.y - smoothedTarget.y) * targetBlendY;
        float cosPitch = cosf(CAMERA_PITCH);
        camera.position = {
            smoothedTarget.x - sinf(cameraYaw) * cosPitch * cameraDistance,
            smoothedTarget.y + sinf(CAMERA_PITCH) * cameraDistance,
            smoothedTarget.z + cosf(cameraYaw) * cosPitch * cameraDistance
        };
        camera.target = smoothedTarget;
        if(gShake>0.01f){ float t=(float)GetTime()*47.0f; float a=gShake*gGame.shakeScale*0.012f;
            camera.position.x+=sinf(t)*a; camera.position.y+=cosf(t*1.31f)*a*0.7f; camera.position.z+=sinf(t*0.83f)*a; }

        // Collisione camera (solo superficie; dungeon cutaway): senza, la camera entrava in terreno, alberi e
        // case e il near plane tagliava la scena a fette diagonali (uno dei
        // glitch in movimento). Campiono il segmento target->camera e
        // accorcio la distanza prima del primo voxel solido.
        if (!inDungeon) {
            Vector3 desired = camera.position;
            Vector3 dir = Vector3Subtract(desired, smoothedTarget);
            float fullDist = Vector3Length(dir);
            if (fullDist > 0.001f) {
                Vector3 stepDir = Vector3Scale(dir, 1.0f / fullDist);
                float allowed = fullDist;
                for (float d = 0.30f; d < fullDist; d += 0.02f) {
                    Vector3 p = Vector3Add(smoothedTarget, Vector3Scale(stepDir, d));
                    int vx = (int)floorf(p.x / CUBE_SIZE);
                    int vy = (int)floorf(p.y / CUBE_SIZE);
                    int vz = (int)floorf(p.z / CUBE_SIZE);
                    if (isSolid(vx, vy, vz)) { allowed = std::max(0.80f, d - 0.18f); break; }
                }
                // Mai sotto la superficie del terreno nel punto camera
                float camGroundY = 0.0f;
                Vector3 camPos = Vector3Add(smoothedTarget, Vector3Scale(stepDir, allowed));
                if (groundHeightAtWorld(camPos.x, camPos.z, camGroundY) &&
                    camPos.y < camGroundY + 0.22f) {
                    camPos.y = camGroundY + 0.22f;
                }
                camera.position = camPos;
            }
        }

        // Rigenera a budget, prima i chunk vicini al player: prima si
        // partiva dall'angolo (0,0) e attorno allo spawn restavano buchi
        // per secondi (pop-in). Budget in millisecondi, non solo conteggio.
        if (!inDungeon) {
            static std::vector<int> dirtyList;
            dirtyList.clear();
            float rebuildRadius = DRAW_DISTANCE + 2.0f;
            float chunkWorldR = CHUNK_SIZE * CUBE_SIZE;
            for (int cz = 0; cz < CHUNKS_Z; cz++)
                for (int cx = 0; cx < CHUNKS_X; cx++) {
                    if (!getChunk(cx, cz).isDirty) continue;
                    float dx = (cx + 0.5f) * chunkWorldR - player.position.x;
                    float dz = (cz + 0.5f) * chunkWorldR - player.position.z;
                    if (dx * dx + dz * dz <= rebuildRadius * rebuildRadius)
                        dirtyList.push_back(cz * CHUNKS_X + cx);
                }
            if (!dirtyList.empty()) {
                float pcx = player.position.x / (CHUNK_SIZE * CUBE_SIZE);
                float pcz = player.position.z / (CHUNK_SIZE * CUBE_SIZE);
                std::sort(dirtyList.begin(), dirtyList.end(), [&](int a, int b) {
                    float ax = (float)(a % CHUNKS_X) - pcx, az = (float)(a / CHUNKS_X) - pcz;
                    float bx = (float)(b % CHUNKS_X) - pcx, bz = (float)(b / CHUNKS_X) - pcz;
                    return (ax * ax + az * az) < (bx * bx + bz * bz);
                });
                auto rebuildStart = std::chrono::high_resolution_clock::now();
                int rebuilt = 0;
                for (int idx : dirtyList) {
                    if (rebuilt >= MAX_REBUILD_PER_FRAME) break;
                    if (rebuilt >= 4) {
                        float elapsedMs = std::chrono::duration<float, std::milli>(
                            std::chrono::high_resolution_clock::now() - rebuildStart).count();
                        if (elapsedMs > REBUILD_BUDGET_MS) break;
                    }
                    buildChunkMesh(idx % CHUNKS_X, idx / CHUNKS_X);
                    rebuilt++;
                }
            }
        }

        // Aggiorno la finestra di debug 10 volte al secondo
        debugStateTimer += dt;
        if (debugStateTimer >= 0.1f) {
            debugStateTimer = 0.0f;
            writeDebugStateFile(player.position.x, player.position.y, player.position.z, player.yaw);
        }

        // Aggiorno le particelle VFX (pool fisso, nessuna allocazione per frame)
        if (ENABLE_VFX) {
            gVfxInDungeon = inDungeon; gVfxDungeonKind = gGame.currentKind;
            int pcx = std::clamp((int)(player.position.x / CUBE_SIZE), 0, WORLD_X - 1);
            int pcz = std::clamp((int)(player.position.z / CUBE_SIZE), 0, WORLD_Z - 1);
            uint8_t pBiome = inDungeon ? BIOME_PORTAL : biomeMap[mapIdx(pcx, pcz)];
            bool onPath = !inDungeon && pathMask[mapIdx(pcx, pcz)] > 0.5f;
            bool moving = hypotf(player.velocity.x, player.velocity.y) > 0.4f;
            updateParticles(dt, player.position, pBiome, onPath, moving);
        }

        // --- Luci finte: scelgo le MAX_FAKE_LIGHTS (16) piu' vicine al player ---
        const std::vector<LightSource>& activeLights = inDungeon ? gDunLights : lightSources;
        if (fogShader.id != 0 && !activeLights.empty()) {
            lightDist2.resize(activeLights.size());
            for (size_t i = 0; i < activeLights.size(); i++) {
                float dx = activeLights[i].pos.x - player.position.x;
                float dy = activeLights[i].pos.y - player.position.y;
                float dz = activeLights[i].pos.z - player.position.z;
                lightDist2[i] = dx * dx + dy * dy + dz * dz;
            }
            float lPos[MAX_FAKE_LIGHTS * 3] = { 0.0f };
            float lCol[MAX_FAKE_LIGHTS * 3] = { 0.0f };
            float lRad[MAX_FAKE_LIGHTS] = { 0.0f };
            int lCount = 0;
            float now = (float)GetTime();
            for (int k = 0; k < MAX_FAKE_LIGHTS; k++) {
                int best = -1; float bestD = 1e18f;
                for (size_t i = 0; i < activeLights.size(); i++) {
                    if (lightDist2[i] < bestD) { bestD = lightDist2[i]; best = (int)i; }
                }
                if (best < 0) break;
                lightDist2[best] = 1e30f; // gia' scelta
                const LightSource& src = activeLights[best];
                // Flicker/pulsazione deterministica in base al tipo di luce
                float mod = 1.0f; // niente flicker: stabilita temporale
                float s = src.intensity * mod;
                lPos[k * 3 + 0] = src.pos.x; lPos[k * 3 + 1] = src.pos.y; lPos[k * 3 + 2] = src.pos.z;
                lCol[k * 3 + 0] = (float)src.color.r / 255.0f * s;
                lCol[k * 3 + 1] = (float)src.color.g / 255.0f * s;
                lCol[k * 3 + 2] = (float)src.color.b / 255.0f * s;
                // Raggio autore in unita' luce -> mondo: 6 celle/unita',
                // alone locale invece di lavaggio globale della mappa.
                lRad[k] = src.radius * CUBE_SIZE * 6.0f;
                lCount++;
            }
            if (fogLightCountLoc >= 0) SetShaderValue(fogShader, fogLightCountLoc, &lCount, SHADER_UNIFORM_INT);
            if (lCount > 0) {
                if (fogLightPosLoc >= 0) SetShaderValueV(fogShader, fogLightPosLoc, lPos, SHADER_UNIFORM_VEC3, lCount);
                if (fogLightColorLoc >= 0) SetShaderValueV(fogShader, fogLightColorLoc, lCol, SHADER_UNIFORM_VEC3, lCount);
                if (fogLightRadiusLoc >= 0) SetShaderValueV(fogShader, fogLightRadiusLoc, lRad, SHADER_UNIFORM_FLOAT, lCount);
            }
        }

        if (fogShader.id != 0) {
            float cameraPos[3] = { camera.position.x, camera.position.y, camera.position.z };
            float shaderTime = autotest ? (float)autotestFrame*(articulatedTour?3.0f:1.0f)/60.0f : (float)GetTime(); // autotest: tempo deterministico
            if (fogCameraLoc >= 0)
                SetShaderValue(fogShader, fogCameraLoc, cameraPos, SHADER_UNIFORM_VEC3);
            if (fogTimeLoc >= 0)
                SetShaderValue(fogShader, fogTimeLoc, &shaderTime, SHADER_UNIFORM_FLOAT);
        }

        // Ambiente: fattori ora/meteo condivisi da shader, cielo e overlay
        float envAlt = sinf(gEnv.dayT * 6.2831853f);
        float envDay = std::clamp(envAlt * 1.6f, 0.0f, 1.0f);
        float envNight = std::clamp(-envAlt * 1.8f, 0.0f, 1.0f);
        float envDusk = std::clamp(1.0f - fabsf(envAlt) * 2.6f, 0.0f, 1.0f);
        if (fogShader.id != 0) {
            float fd = inDungeon ? (gDunKind==1?0.007f:(gDunKind==2?0.010f:(gDunKind==3?0.0085f:0.012f))) : FOG_DISTANCE_DENSITY;
            if (!inDungeon && gEnv.weather==1) fd *= 1.45f;
            if (!inDungeon && gEnv.weather==2) fd *= 1.25f;
            if (!inDungeon && gEnv.weather==3) fd *= 2.3f;
            float ft = inDungeon ? -10.0f : FOG_TOP_Y;
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogDensity"), &fd, SHADER_UNIFORM_FLOAT);
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogTop"), &ft, SHADER_UNIFORM_FLOAT);
            float ls = (inDungeon && gDunKind==3) ? 0.32f : 0.58f;
            if (!inDungeon) ls += envNight * 0.42f + envDusk * 0.18f; // lanterne protagoniste di notte
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "lightScale"), &ls, SHADER_UNIFORM_FLOAT);
            // Palette dungeon per bioma + fog superficie da ora/meteo
            float fc[3] = { 92.0f/255.0f, 62.0f/255.0f, 128.0f/255.0f };
            if (inDungeon && gDunKind==1) { fc[0]=54.0f/255.0f; fc[1]=86.0f/255.0f; fc[2]=58.0f/255.0f; }
            if (inDungeon && gDunKind==2) { fc[0]=96.0f/255.0f; fc[1]=78.0f/255.0f; fc[2]=64.0f/255.0f; }
            if (inDungeon && gDunKind==0) { fc[0]=70.0f/255.0f; fc[1]=52.0f/255.0f; fc[2]=110.0f/255.0f; }
            if (inDungeon && gDunKind==3) { fc[0]=52.0f/255.0f; fc[1]=34.0f/255.0f; fc[2]=86.0f/255.0f; }
            if (!inDungeon) {
                fc[0] = (92.0f + envDay*58.0f + envDusk*110.0f - envNight*34.0f)/255.0f;
                fc[1] = (62.0f + envDay*66.0f + envDusk*36.0f - envNight*22.0f)/255.0f;
                fc[2] = (128.0f + envDay*52.0f - envDusk*34.0f - envNight*30.0f)/255.0f;
                if (gEnv.weather==1||gEnv.weather==3) { fc[0]=104.0f/255.0f; fc[1]=102.0f/255.0f; fc[2]=128.0f/255.0f; }
            }
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "fogColor"), fc, SHADER_UNIFORM_VEC3);
            float sunCol[3] = { 0.34f + envDay*0.78f + envDusk*0.30f, 0.38f + envDay*0.68f + envDusk*0.08f, 0.62f + envDay*0.42f - envDusk*0.20f };
            if (inDungeon) { sunCol[0]=0.85f; sunCol[1]=0.82f; sunCol[2]=0.90f; }
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "sunColor"), sunCol, SHADER_UNIFORM_VEC3);
            float amb[3] = { 1.02f - envNight*0.58f + envDusk*0.04f, 1.0f - envNight*0.56f, 1.02f - envNight*0.34f };
            if (!inDungeon && (gEnv.weather==1||gEnv.weather==3)) { amb[0]*=0.82f; amb[1]*=0.85f; amb[2]*=0.92f; }
            if (inDungeon) { amb[0]=1.0f; amb[1]=1.0f; amb[2]=1.0f; }
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "ambientTint"), amb, SHADER_UNIFORM_VEC3);
            SetShaderValue(scatterShader, GetShaderLocation(scatterShader, "ambientTint"), amb, SHADER_UNIFORM_VEC3);
            float seasonF = (float)gEnv.season;
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "season"), &seasonF, SHADER_UNIFORM_FLOAT);
            float sat = inDungeon ? 1.08f : (1.02f + envDay*0.08f + envDusk*0.05f - envNight*0.10f - ((gEnv.weather==1||gEnv.weather==3)?0.22f:0.0f));
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "saturation"), &sat, SHADER_UNIFORM_FLOAT);
            SetShaderValue(scatterShader, GetShaderLocation(scatterShader, "saturation"), &sat, SHADER_UNIFORM_FLOAT);
            float wind[2] = { cosf(gEnv.windAngle)*gEnv.windStrength, sinf(gEnv.windAngle)*gEnv.windStrength };
            SetShaderValue(fogShader, GetShaderLocation(fogShader, "windVec"), wind, SHADER_UNIFORM_VEC2);
            SetShaderValue(scatterShader, GetShaderLocation(scatterShader, "windVec"), wind, SHADER_UNIFORM_VEC2);
        }
        // Sole lento dinamico + shadow map morbida (PCF nello shader)
        float sunAngle = gEnv.dayT * 6.2831853f;
        Vector3 sunDir = inDungeon
            ? Vector3Normalize(Vector3{ cosf(0.7f)*0.72f, 0.62f, sinf(0.7f)*0.55f })
            : Vector3Normalize(Vector3{ cosf(sunAngle)*0.78f, std::max(0.14f, sinf(sunAngle))*0.85f + 0.10f, sinf(sunAngle*0.7f)*0.45f });
        if (fogSunLoc >= 0) { float sd[3]={sunDir.x,sunDir.y,sunDir.z};
            SetShaderValue(fogShader, fogSunLoc, sd, SHADER_UNIFORM_VEC3); }
        if (scatterTimeLoc >= 0) { float t=autotest ? (float)autotestFrame*(articulatedTour?3.0f:1.0f)/60.0f : (float)GetTime();
            SetShaderValue(scatterShader, scatterTimeLoc, &t, SHADER_UNIFORM_FLOAT); }
        if (scatterCameraLoc >= 0) { float cp[3]={player.position.x,player.position.y,player.position.z};
            SetShaderValue(scatterShader, scatterCameraLoc, cp, SHADER_UNIFORM_VEC3); }
        if (!inDungeon) {
            Camera3D shadowCam = {0};
            shadowCam.position = Vector3Add(player.position, Vector3Scale(sunDir, 4.0f));
            shadowCam.target = player.position;
            shadowCam.up = {0,1,0}; shadowCam.fovy = 4.2f;
            shadowCam.projection = CAMERA_ORTHOGRAPHIC;
            BeginTextureMode(shadowRT);
                ClearBackground(WHITE);
                BeginMode3D(shadowCam);
                    Matrix lightView = GetCameraMatrix(shadowCam);
                    Matrix lightProj = rlGetMatrixProjection();
                    float chunkWorldS = CHUNK_SIZE * CUBE_SIZE;
                    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++){
                        const Chunk& ch=getChunk(cx,cz); if(!ch.hasMesh) continue;
                        float dx=(cx+.5f)*chunkWorldS-player.position.x;
                        float dz=(cz+.5f)*chunkWorldS-player.position.z;
                        if(dx*dx+dz*dz>2.6f*2.6f) continue;
                        DrawMesh(ch.mesh, depthMaterial, MatrixTranslate(cx*chunkWorldS,0,cz*chunkWorldS));
                        for (const Mesh& mm : ch.microMeshes)
                            DrawMesh(mm, depthMaterial, MatrixTranslate(cx*chunkWorldS,0,cz*chunkWorldS));
                        const SmallChunkMeshes& sm=smallMeshes[(size_t)cz*CHUNKS_X+cx];
                        for (const Mesh& mm : sm.nearMeshes)
                            DrawMesh(mm, depthMaterial, MatrixIdentity());
                    }
                EndMode3D();
            EndTextureMode();
            Matrix lightVP = MatrixMultiply(lightProj, lightView);
            if (fogLightVPLoc >= 0) SetShaderValueMatrix(fogShader, fogLightVPLoc, lightVP);
            if (fogShadowMapLoc >= 0) SetShaderValueTexture(fogShader, fogShadowMapLoc, shadowRT.texture);
            if (fogShadowEnabledLoc >= 0) { int en=1;
                SetShaderValue(fogShader, fogShadowEnabledLoc, &en, SHADER_UNIFORM_INT); }
        } else if (fogShadowEnabledLoc >= 0) { int en=0;
            SetShaderValue(fogShader, fogShadowEnabledLoc, &en, SHADER_UNIFORM_INT); }
        BeginTextureMode(renderTarget);
            ClearBackground(BLACK); // pulisce anche il depth del render target
            drawVoidGradient(inDungeon && gDunKind==3, autotest ? (float)autotestFrame/60.0f : (float)GetTime());

            // --- Lente occlusione: attiva solo se un raggio camera->player
            // (piedi/busto/testa) colpisce un solido; forza ammorbidita.
            {
                bool occluded = false;
                const float heights[3] = {0.020f, 0.045f, 0.070f};
                for (int hi = 0; hi < 3 && !occluded; hi++) {
                    Vector3 target = {player.position.x, playerVisualY + heights[hi], player.position.z};
                    Vector3 seg = Vector3Subtract(target, camera.position);
                    float segLen = Vector3Length(seg);
                    for (float d = 0.25f; d < segLen - 0.06f && !occluded; d += 0.012f) {
                        Vector3 q = Vector3Add(camera.position, Vector3Scale(seg, d / segLen));
                        int vx = (int)floorf(q.x / CUBE_SIZE);
                        int vy = (int)floorf(q.y / CUBE_SIZE);
                        int vz = (int)floorf(q.z / CUBE_SIZE);
                        if (inDungeon) {
                            uint8_t id = dunGet(vx, vy, vz);
                            if (id != AIR && id != WATER && id != WATER_DEEP &&
                                id != CLOUD && id != CLOUD_SOFT && id != WATERFALL) occluded = true;
                        } else if (isSolid(vx, vy, vz)) occluded = true;
                    }
                }
                float lensTarget = occluded ? 1.0f : 0.0f;
                float rate = (lensTarget > lensStrength) ? dt / 0.16f : dt / 0.28f;
                lensStrength += std::clamp(lensTarget - lensStrength, -rate, rate);
                Vector3 playerCenter = {player.position.x, playerVisualY + PLAYER_CUBE_SIZE, player.position.z};
                Vector2 sp = GetWorldToScreenEx(playerCenter, camera, 1920, 1080);
                float centerPx[2] = {sp.x, 1080.0f - sp.y}; // gl_FragCoord: origine basso-sinistra
                float feet[3] = {player.position.x, playerVisualY, player.position.z};
                int pass0 = 0;
                if (fogLensCenterLoc >= 0) SetShaderValue(fogShader, fogLensCenterLoc, centerPx, SHADER_UNIFORM_VEC2);
                if (fogLensPlayerLoc >= 0) SetShaderValue(fogShader, fogLensPlayerLoc, feet, SHADER_UNIFORM_VEC3);
                if (fogLensStrengthLoc >= 0) SetShaderValue(fogShader, fogLensStrengthLoc, &lensStrength, SHADER_UNIFORM_FLOAT);
                if (fogLensPassLoc >= 0) SetShaderValue(fogShader, fogLensPassLoc, &pass0, SHADER_UNIFORM_INT);
                if (scatterLensCenterLoc >= 0) SetShaderValue(scatterShader, scatterLensCenterLoc, centerPx, SHADER_UNIFORM_VEC2);
                if (scatterLensPlayerLoc >= 0) SetShaderValue(scatterShader, scatterLensPlayerLoc, feet, SHADER_UNIFORM_VEC3);
                if (scatterLensStrengthLoc >= 0) SetShaderValue(scatterShader, scatterLensStrengthLoc, &lensStrength, SHADER_UNIFORM_FLOAT);
                if (scatterLensPassLoc >= 0) SetShaderValue(scatterShader, scatterLensPassLoc, &pass0, SHADER_UNIFORM_INT);
            }
            BeginMode3D(camera);
              auto drawScene = [&](bool lensOnly) {
                // Disegno solo i chunk entro la distanza utile e nel cono di
                // vista: prima erano tutti (10.400 draw call a chunk 16).
                if (inDungeon) {
                    if (!lensOnly) { // Night32: conteggio reale post-culling
                        drawnChunksLastFrame = 0;
                        drawnVerticesLastFrame = 0;
                    }
                    for (size_t mi = 0; mi < dungeonMeshes.size(); mi++) {
                        if (!lensOnly && mi < gDunMeshBounds.size()) { // culling dungeon: solo mesh vicine
                            const DunMeshBounds& b = gDunMeshBounds[mi];
                            float qx = std::clamp(player.position.x, b.minX, b.maxX);
                            float qz = std::clamp(player.position.z, b.minZ, b.maxZ);
                            float ndx = qx - player.position.x, ndz = qz - player.position.z;
                            if (ndx * ndx + ndz * ndz > 3.6f * 3.6f) continue;
                        }
                        if (lensOnly && mi < gDunMeshBounds.size()) {
                            const DunMeshBounds& b = gDunMeshBounds[mi];
                            float qx = std::clamp(player.position.x, b.minX, b.maxX);
                            float qz = std::clamp(player.position.z, b.minZ, b.maxZ);
                            float ndx = qx - player.position.x, ndz = qz - player.position.z;
                            if (ndx * ndx + ndz * ndz > 0.80f * 0.80f) continue;
                        }
                        DrawMesh(dungeonMeshes[mi], material, MatrixIdentity());
                        if (!lensOnly) {
                            drawnChunksLastFrame++;
                            drawnVerticesLastFrame += dungeonMeshes[mi].vertexCount;
                        }
                    }
                    if (!lensOnly && !gDunCloudMeshes.empty()) {
                        int pass2 = 2;
                        if (fogLensPassLoc >= 0) SetShaderValue(fogShader, fogLensPassLoc, &pass2, SHADER_UNIFORM_INT);
                        BeginBlendMode(BLEND_ALPHA);
                        rlDisableDepthMask();
                        for (size_t mi = 0; mi < gDunCloudMeshes.size(); mi++) {
                            if (mi < gDunCloudBounds.size()) {
                                const DunMeshBounds& b = gDunCloudBounds[mi];
                                float qx = std::clamp(player.position.x, b.minX, b.maxX);
                                float qz = std::clamp(player.position.z, b.minZ, b.maxZ);
                                float ndx = qx - player.position.x, ndz = qz - player.position.z;
                                if (ndx * ndx + ndz * ndz > 3.6f * 3.6f) continue;
                            }
                            DrawMesh(gDunCloudMeshes[mi], material, MatrixIdentity());
                            drawnChunksLastFrame++;
                            drawnVerticesLastFrame += gDunCloudMeshes[mi].vertexCount;
                        }
                        rlEnableDepthMask();
                        EndBlendMode();
                        int pass0 = 0;
                        if (fogLensPassLoc >= 0) SetShaderValue(fogShader, fogLensPassLoc, &pass0, SHADER_UNIFORM_INT);
                    }
                } else {
                    Vector3 camForward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
                    float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
                    if (!lensOnly) {
                        drawnChunksLastFrame = 0;
                        drawnVerticesLastFrame = 0;
                        gMicroDrawnQuads = 0;
                        gMicroDrawnVertices = 0;
                    }
                    for (int cz = 0; cz < CHUNKS_Z; cz++) {
                        for (int cx = 0; cx < CHUNKS_X; cx++) {
                            const Chunk& ch = getChunk(cx, cz);
                            if (!ch.hasMesh) continue;
                            Vector3 center = {
                                (cx + 0.5f) * chunkWorld,
                                player.position.y,
                                (cz + 0.5f) * chunkWorld
                            };
                            if (lensOnly) { // anello lente: solo chunk vicino al player
                                float ndx = center.x - player.position.x;
                                float ndz = center.z - player.position.z;
                                if (ndx * ndx + ndz * ndz > 0.85f * 0.85f) continue;
                            }
                            Vector3 toChunk = Vector3Subtract(center, camera.position);
                            float dist = Vector3Length(toChunk);
                            if (dist > DRAW_DISTANCE + chunkWorld) continue;
                            // Cono conservativo: mezza diagonale FOV + raggio angolare chunk
                            float cosAngle = Vector3DotProduct(camForward, toChunk) / std::max(dist, 0.001f);
                            float chunkRadius = chunkWorld * 0.85f;
                            float cosLimit = cosf(1.10f + atan2f(chunkRadius, std::max(dist, 0.001f)));
                            if (dist > chunkWorld * 2.0f && cosAngle < cosLimit) continue;
                            Matrix transform = MatrixTranslate(
                                cx * chunkWorld, 0.0f, cz * chunkWorld);
                            DrawMesh(ch.mesh, material, transform);
                            for (const Mesh& mm : ch.microMeshes) DrawMesh(mm, material, transform);
                            if (!lensOnly) {
                                drawnChunksLastFrame++;
                                drawnVerticesLastFrame += ch.vertexCount + ch.microVertexCount;
                                gMicroDrawnQuads += ch.microQuadCount;
                                gMicroDrawnVertices += ch.microVertexCount;
                            }
                        }
                    }
                }

                // Scatter leggero: culling chunk 2,15 unita', LOD+vento in shader
                if (!inDungeon) {
                    float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
                    if (!lensOnly) { gScatterDrawnInstances = 0; gScatterDrawnVertices = 0; }
                    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++){
                        size_t si=(size_t)cz*CHUNKS_X+cx;
                        if(scatterMeshes[si].vertexCount==0) continue;
                        float dx=(cx+.5f)*chunkWorld-player.position.x;
                        float dz=(cz+.5f)*chunkWorld-player.position.z;
                        float rad = lensOnly ? 0.85f : 2.3f;
                        if(dx*dx+dz*dz>rad*rad) continue;
                        DrawMesh(scatterMeshes[si], scatterMaterial, MatrixIdentity());
                        if (!lensOnly) {
                            gScatterDrawnInstances += scatterChunkInstances[si];
                            gScatterDrawnVertices += scatterMeshes[si].vertexCount;
                        }
                    }
                }
                // Prop piccoli 1/8 vicino, LOD 1/4 lontano: una sola mesh
                // per chunk secondo distanza, culling oltre SMALL_PROP_DRAW_DIST.
                if (!inDungeon) {
                    float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
                    if (!lensOnly) {
                        gSmallPropDrawnNearInstances=0; gSmallPropDrawnFarInstances=0;
                        gSmallPropDrawnNearVertices=0; gSmallPropDrawnFarVertices=0;
                        gSmallPropDrawnNearQuads=0; gSmallPropDrawnFarQuads=0;
                    }
                    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++){
                        size_t si=(size_t)cz*CHUNKS_X+cx;
                        const SmallChunkMeshes& sm=smallMeshes[si];
                        if(sm.nearMeshes.empty()&&sm.farMeshes.empty())continue;
                        float dx=(cx+.5f)*chunkWorld-player.position.x;
                        float dz=(cz+.5f)*chunkWorld-player.position.z;
                        float dist=sqrtf(dx*dx+dz*dz);
                        if(lensOnly && dist>0.85f)continue;
                        if(dist>SMALL_PROP_DRAW_DIST+chunkWorld*0.75f)continue;
                        if(dist<=SMALL_PROP_NEAR_DIST+chunkWorld*0.45f){
                            for(const Mesh&mm:sm.nearMeshes)DrawMesh(mm,scatterMaterial,MatrixIdentity());
                            if (!lensOnly) {
                                gSmallPropDrawnNearInstances+=sm.nearInstances;
                                gSmallPropDrawnNearVertices+=sm.nearVertices;
                                gSmallPropDrawnNearQuads+=sm.nearQuads;
                            }
                        }else{
                            for(const Mesh&mm:sm.farMeshes)DrawMesh(mm,scatterMaterial,MatrixIdentity());
                            if (!lensOnly) {
                                gSmallPropDrawnFarInstances+=sm.farInstances;
                                gSmallPropDrawnFarVertices+=sm.farVertices;
                                gSmallPropDrawnFarQuads+=sm.farQuads;
                            }
                        }
                    }
                }
              };
              drawScene(false); // pass opaco: la lente scava il nucleo nel foreground
                // Personaggio: due cubi blu impilati, uno sopra l'altro,
                // ognuno grande il doppio di un cubo della terra
                drawGameActors(player.position,playerVisualY,player.yaw,(float)GetTime()*8.0f*(hypotf(player.velocity.x,player.velocity.y)>0.05f?1.0f:0.15f),inDungeon);
                // Pass lente: anello foreground con alpha a gradiente sopra
                // player/sfondo, depth mask off (niente buchi di sorting).
                if (lensStrength > 0.01f) {
                    int pass1 = 1;
                    if (fogLensPassLoc >= 0) SetShaderValue(fogShader, fogLensPassLoc, &pass1, SHADER_UNIFORM_INT);
                    if (scatterLensPassLoc >= 0) SetShaderValue(scatterShader, scatterLensPassLoc, &pass1, SHADER_UNIFORM_INT);
                    BeginBlendMode(BLEND_ALPHA);
                    rlDisableDepthMask();
                    drawScene(true);
                    rlEnableDepthMask();
                    EndBlendMode();
                    int pass0 = 0;
                    if (fogLensPassLoc >= 0) SetShaderValue(fogShader, fogLensPassLoc, &pass0, SHADER_UNIFORM_INT);
                    if (scatterLensPassLoc >= 0) SetShaderValue(scatterShader, scatterLensPassLoc, &pass0, SHADER_UNIFORM_INT);
                }
            EndMode3D();

            // Particelle VFX: quadratini voxel colorati proiettati in 2D sopra la scena 3D
            BeginBlendMode(BLEND_ALPHA);
            drawParticles(player.position, camera); drawDamageNumbers(camera);
            if (!inDungeon) drawWeatherOverlay(autotest ? (float)autotestFrame/60.0f : (float)GetTime());
            EndBlendMode();

            if (inDungeon) drawDungeonMinimap(player.position);
            { bool _nv=false; if(!inDungeon&&gDetailVillageSpotOk){float dx=player.position.x/CUBE_SIZE-gDetailVillageSpot.x,dz=player.position.z/CUBE_SIZE-gDetailVillageSpot.y;_nv=dx*dx+dz*dz<82*82;}
              drawGameUI(inDungeon,_nv); }
            if (articulatedTour) {
                int tw = MeasureText(articulatedCaption, 30);
                DrawRectangle(960-tw/2-18, 992, tw+36, 52, Color{18,14,28,205});
                DrawText(articulatedCaption, 960-tw/2, 1004, 30, Color{255,232,190,255});
            }
            if (interactPrompt) {
                int tw = MeasureText(interactPrompt, 30);
                DrawRectangle(960-tw/2-14, 900, tw+28, 42, Color{18,14,28,190});
                DrawText(interactPrompt, 960-tw/2, 908, 24, Color{255,232,190,255});
            }
            if (transitionFade > 0.0f)
                DrawRectangle(0,0,1920,1080,Color{8,5,18,(unsigned char)(transitionFade*255.0f)});
        EndTextureMode();
        BeginDrawing();
            DrawTexturePro(renderTarget.texture,
                Rectangle{ 0.0f, 0.0f, 1920.0f, -1080.0f },
                Rectangle{ 0.0f, 0.0f, 1280.0f, 720.0f },
                Vector2{ 0.0f, 0.0f }, 0.0f, WHITE);
        EndDrawing();

        if (autotest) {
            autotestFrame++;
            if (autotestFramesPrefix && autotestFrame > 3 && ((autotestFrame % 3) == 0 || articulatedTour)) {
                char framePath[512];
                snprintf(framePath, sizeof(framePath), "%s%04d.png", autotestFramesPrefix, autotestFrame);
                TakeScreenshot(framePath);
            }
            if (autotestFrame >= autotestFrames || articulatedTourFinished) {
                if (autotestShot) TakeScreenshot(autotestShot);
                if (inDungeon) printSeparationAudit(player.position);
                int measured = std::max(1, autotestFrame - 6);
                double avgMs = autotestFrameMsTotal / (double)measured;
                printf("AUTOTEST frames=%d avg_frame_ms=%.2f max_frame_ms=%.2f fps=%.1f drawn_chunks=%d drawn_vertices=%ld micro_quads=%ld micro_vertices=%ld micro_max_chunk_quads=%d scatter_instances=%d scatter_vertices=%d small_near_instances=%d small_near_vertices=%ld small_near_quads=%ld small_far_instances=%d small_far_vertices=%ld small_far_quads=%ld player=%.3f,%.3f,%.3f\n",
                       autotestFrame, avgMs, autotestFrameMsMax,
                       avgMs > 0.0 ? 1000.0 / avgMs : 0.0, drawnChunksLastFrame,
                       drawnVerticesLastFrame, gMicroDrawnQuads, gMicroDrawnVertices,
                       gMicroMaxChunkQuads, gScatterDrawnInstances, gScatterDrawnVertices,
                       gSmallPropDrawnNearInstances, gSmallPropDrawnNearVertices, gSmallPropDrawnNearQuads,
                       gSmallPropDrawnFarInstances, gSmallPropDrawnFarVertices, gSmallPropDrawnFarQuads,
                       player.position.x, player.position.y, player.position.z);
                fflush(stdout);
                break;
            }
        }
    }

    // Pulizia: libero le mesh, il materiale e chiudo la finestra
    for (Mesh& m : dungeonMeshes) UnloadMesh(m);
    for (auto& ch : chunks) {
        if (ch.hasMesh) UnloadMesh(ch.mesh);
        for (Mesh& mm : ch.microMeshes) UnloadMesh(mm);
    }
    for (Mesh& mm : scatterMeshes) if (mm.vertexCount > 0) UnloadMesh(mm);
    for (auto& sm : smallMeshes) {
        for (Mesh& mm : sm.nearMeshes) UnloadMesh(mm);
        for (Mesh& mm : sm.farMeshes) UnloadMesh(mm);
    }

    // Niente UnloadMaterial: material.shader e' fogShader, scaricarli
    // entrambi era un double free alla chiusura.
    if (fogShader.id != 0) UnloadShader(fogShader);
    shutdownAudioGame();
    CloseWindow();
    return 0;
}
