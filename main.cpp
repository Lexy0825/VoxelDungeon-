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
constexpr float GRASS_DENSITY         = 0.55f;  // densita' ciuffi d'erba sul verde
constexpr float FLOWER_DENSITY        = 0.14f;  // densita' fiori sul verde
constexpr float TREE_DENSITY          = 1.0f;   // densita' alberi (0..1)
constexpr float ROCK_DENSITY          = 1.0f;   // densita' massi e rocce
constexpr float CRYSTAL_DENSITY       = 1.0f;   // densita' cristalli
constexpr float LANTERN_SPACING       = 70.0f;  // distanza (celle) tra lanterne sul percorso
constexpr int   MAX_STATIC_DECORATION_VOXELS = 450000; // budget voxel decorativi statici
constexpr int   MAX_PARTICLES         = 800;    // particelle dinamiche attive massime
constexpr int   MAX_FAKE_LIGHTS       = 16;     // luci finte massime nello shader
constexpr bool  ENABLE_VFX            = false; // particelle 2D: scintillio/confetti in movimento   // particelle e blob shadow attivi
constexpr bool  ENABLE_DEBUG_ZONE_COLORS = false; // false = colori artistici, F1 per i colori tecnici

// Parametri del personaggio e della camera
constexpr float PLAYER_MOVE_SPEED       = 0.48f; // velocita' massima (unita' mondo/s, ~50 celle/s)
constexpr float PLAYER_ACCEL_RATE       = 7.0f;  // morbidezza di partenza/arresto
constexpr float PLAYER_TURN_SPEED       = 2.5f;  // velocita' rotazione personaggio (rad/s)
constexpr int   PLAYER_MAX_STEP_UP      = 2;     // massimo dislivello scalabile (in voxel)
constexpr float CAMERA_INITIAL_DISTANCE = 2.10f;  // distanza iniziale (voxel piu' leggibili)
constexpr float CAMERA_MIN_DISTANCE     = 1.35f;  // zoom minimo (camera piu' vicina)
constexpr float CAMERA_MAX_DISTANCE     = 2.8f;  // zoom massimo (camera piu' lontana)
constexpr float CAMERA_ZOOM_SPEED       = 2.0f;  // velocita' zoom col D-pad (unita'/s)
constexpr float CAMERA_PITCH            = 0.78f; // vista isometrica dall'alto, stile dungeon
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
    WATER_DEEP = 54, WATER_FOAM = 55, SAND = 56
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
    Mesh mesh    = { 0 }; // mesh raylib del chunk
    int vertexCount = 0;  // vertici mesh (statistica rendering)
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
        case LANTERN: case PORTAL: case MUSHROOM_GLOW: case WINDOW_GLOW: return true;
        default: return false;
    }
}

// Colori base della palette artistica dei materiali decorativi
static Color artisticPalette(uint8_t id) {
    switch (id) {
        case PATH_DIRT:       return Color{ 138, 106, 72, 255 };
        case PATH_STONE:      return Color{ 158, 146, 124, 255 };
        case GRASS:           return Color{ 74, 138, 62, 255 };
        case GRASS_DARK:      return Color{ 64, 116, 54, 255 };
        case MOSS:            return Color{ 92, 140, 66, 255 };
        case ROCK:            return Color{ 132, 126, 118, 255 };
        case ROCK_DARK:       return Color{ 92, 88, 86, 255 };
        case CLIFF:           return Color{ 152, 112, 80, 255 };
        case WOOD:            return Color{ 138, 98, 60, 255 };
        case WOOD_DARK:       return Color{ 92, 62, 40, 255 };
        case LEAVES:          return Color{ 74, 148, 62, 255 };
        case LEAVES_DARK:     return Color{ 46, 102, 46, 255 };
        case LEAVES_LIGHT:    return Color{ 116, 182, 78, 255 };
        case LEAVES_PINK:     return Color{ 228, 128, 168, 255 };
        case LEAVES_PINK_LIGHT: return Color{ 248, 180, 204, 255 };
        case LEAVES_PINK_DARK:  return Color{ 196, 96, 140, 255 };
        case FLOWER_RED:      return Color{ 214, 64, 62, 255 };
        case FLOWER_YELLOW:   return Color{ 240, 206, 74, 255 };
        case FLOWER_WHITE:    return Color{ 236, 236, 228, 255 };
        case CRYSTAL_CYAN:    return Color{ 86, 224, 224, 255 };
        case CRYSTAL_PURPLE:  return Color{ 168, 92, 232, 255 };
        case CRYSTAL_BLUE:    return Color{ 96, 180, 248, 255 };
        case LAVA:            return Color{ 240, 110, 36, 255 };
        case WATER:           return Color{ 64, 132, 196, 255 };
        case LANTERN:         return Color{ 255, 214, 124, 255 };
        case PORTAL:          return Color{ 164, 76, 238, 255 };
        case ROOF_RED:        return Color{ 192, 62, 52, 255 };
        case FABRIC_RED:      return Color{ 200, 58, 54, 255 };
        case FABRIC_WHITE:    return Color{ 232, 226, 214, 255 };
        case METAL_DARK:      return Color{ 78, 82, 92, 255 };
        case GRASS_TUFT:      return Color{ 120, 180, 76, 255 };
        case VINE:            return Color{ 54, 112, 52, 255 };
        case FARM_SOIL:       return Color{ 104, 74, 50, 255 };
        case CROP:            return Color{ 190, 168, 68, 255 };
        case MUSHROOM_GLOW:   return Color{ 120, 224, 196, 255 };
        case WINDOW_GLOW:     return Color{ 255, 214, 132, 255 };
        case PRODUCE_RED:     return Color{ 206, 72, 52, 255 };
        case PRODUCE_YELLOW:  return Color{ 238, 196, 64, 255 };
        case PLASTER:         return Color{ 232, 216, 188, 255 };
        case STONE_BRICK:     return Color{ 150, 148, 146, 255 };
        case GLASS:           return Color{ 150, 214, 226, 255 };
        case ROOF_DARK:       return Color{ 104, 52, 48, 255 };
        case CLOTH_BLUE:      return Color{ 62, 96, 168, 255 };
        case HAY:             return Color{ 214, 178, 84, 255 };
        case CLAY:            return Color{ 176, 102, 70, 255 };
        case FLOWER_PURPLE:   return Color{ 150, 92, 210, 255 };
        case FLOWER_PINK:     return Color{ 238, 132, 182, 255 };
        case WATER_DEEP:      return Color{ 26, 78, 138, 255 };
        case WATER_FOAM:      return Color{ 226, 244, 248, 255 };
        case SAND:            return Color{ 198, 176, 128, 255 };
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
    float h1 = valueNoise(x * 0.085f, z * 0.085f, gWorldSeed + 8201u);
    float h2 = valueNoise(x * 0.030f, z * 0.030f, gWorldSeed + 8203u);
    switch (id) {
        case PLAIN: return (h1 > 0.78f) ? artisticPalette(PATH_STONE) : artisticPalette(PATH_DIRT);
        case SLOPE:
            if (h2 < 0.34f) return artisticPalette(GRASS_DARK);
            if (h1 > 0.80f) return artisticPalette(MOSS);
            return artisticPalette(GRASS);
        case PEAK: return (h2 > 0.48f) ? artisticPalette(CLIFF) : artisticPalette(ROCK);
        case WALL: {
            int depth = (topY > 0) ? (topY - y) : 99;
            if (topId == SLOPE) {
                if (depth <= 1) return artisticPalette(GRASS_DARK);
                if (depth <= 3) return artisticPalette(PATH_DIRT);
                return (h1 < 0.5f) ? artisticPalette(ROCK_DARK) : artisticPalette(ROCK);
            }
            if (topId == PLAIN) {
                if (depth <= 3) return artisticPalette(PATH_DIRT);
                return (h1 < 0.5f) ? artisticPalette(PATH_STONE) : artisticPalette(ROCK);
            }
            if (topId == PEAK) return (h1 < 0.5f) ? artisticPalette(CLIFF) : artisticPalette(ROCK);
            return (h1 < 0.5f) ? artisticPalette(ROCK_DARK) : artisticPalette(ROCK);
        }
        // I picchi decorativi nel void restano gialli/arancioni
        case VOID_PEAK: return Color{ 190, 164, 96, 255 };
        case VOID_ROCK: return Color{ 142, 104, 74, 255 };
        default: return artisticPalette(id);
    }
}

// Tipi di luce finta (Fase G) e di particella VFX
enum LightKind : uint8_t { LIGHT_LANTERN = 0, LIGHT_CRYSTAL_CYAN = 1, LIGHT_CRYSTAL_PURPLE = 2,
                           LIGHT_LAVA = 3, LIGHT_PORTAL = 4, LIGHT_WINDOW = 5, LIGHT_ALTAR = 6 };
enum ParticleKind : uint8_t { PART_FIREFLY = 0, PART_LEAF = 1, PART_DUST = 2, PART_SMOKE = 3,
                              PART_SPARK = 4, PART_PORTAL = 5, PART_EMBER = 6, PART_SPLASH = 7 };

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
        uint8_t wb = (i < 2 || (i % 5 == 0)) ? WOOD_DARK : WOOD;
        decoSet(tx, ty, tz, wb);
        if (big && i < height - 2) { decoSet(tx + 1, ty, tz, wb); decoSet(tx, ty, tz + 1, wb); decoSet(tx + 1, ty, tz + 1, wb); }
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
        float br = rng.range(2.6f, 3.8f) * (big ? 1.4f : 1.0f);
        placeLeafBlob(bx, by + blen / 2 + 2, bz, br, seed + (uint32_t)b * 17u, pink, canopyBase, canopyTopY);
    }
    // Chioma principale: blob centrale + blob secondario in cima
    float mainR = rng.range(4.2f, 5.6f) * (big ? 1.45f : 1.0f);
    placeLeafBlob(ttx, tty + 1, ttz, mainR, seed + 101u, pink, canopyBase, canopyTopY);
    placeLeafBlob(ttx + (int)rng.range(-2.0f, 2.99f), tty + 3, ttz + (int)rng.range(-2.0f, 2.99f), mainR * 0.72f, seed + 103u, pink, canopyBase, canopyTopY);
    decoSet(ttx, tty + 1, ttz, WOOD_DARK);
    // Occupazione: solo il tronco blocca (la chioma puo' sporgere)
    occMark(x, z, true);
    if (big) circleOcc(x, z, 1, true);
    treeSpots.push_back(TreeSpot{ Vector2{ (float)x, (float)z }, topY, (uint8_t)(pink ? 2 : 0) });
    decoStats.trees++; if (pink) decoStats.pinkTrees++; else decoStats.oaks++;
}

// Pino voxel: tronco visibile e livelli conici di foglie sempre piu' stretti
static void placePineTree(int x, int z, int topY, int height, uint32_t seed) {
    for (int i = 0; i < height; i++) decoSet(x, topY + 1 + i, z, (i % 6 == 5) ? WOOD_DARK : WOOD);
    int top = topY + height;
    int layers = std::max(6, height / 2);
    for (int l = 0; l < layers; l++) {
        int ly = top - layers + l + 2;
        float tt = (float)l / (float)(layers - 1);
        float r = (1.0f - tt) * 4.6f + 1.0f;
        int ri = (int)ceilf(r);
        for (int dz = -ri; dz <= ri; dz++) for (int dx = -ri; dx <= ri; dx++) {
            float wob = (hash3D(x + dx, ly, z + dz, seed + 31u) - 0.5f) * 0.9f;
            if ((float)(dx * dx + dz * dz) + wob > r * r) continue;
            uint8_t lb = (tt < 0.30f) ? LEAVES_DARK : ((tt > 0.70f && ((dx + dz) & 1) == 0) ? LEAVES_LIGHT : LEAVES);
            decoSet(x + dx, ly, z + dz, lb);
        }
    }
    decoSet(x, top + 2, z, LEAVES_LIGHT);
    occMark(x, z, true);
    treeSpots.push_back(TreeSpot{ Vector2{ (float)x, (float)z }, topY, 1 });
    decoStats.trees++; decoStats.pines++;
}

// Cespuglio voxel irregolare, con eventuali fiorellini/bacche in cima
static void placeBush(int x, int z, int topY, uint32_t seed, bool withFlowers) {
    Rng rng = { seed ^ 0x51b0b5u };
    int radius = 2 + (int)(rng.f() * 2.0f);  // 2..3
    int height = 3 + (int)(rng.f() * 3.0f);  // 3..5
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
        addLight(lp, purple ? Color{ 150, 90, 255, 255 } : Color{ 80, 230, 235, 255 }, 3.4f, 0.9f,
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
        decoSet(x + dx, topY + 1 + dy, z + dz, edge ? WOOD_DARK : WOOD);
    }
    circleOcc(x + 1, z + 1, 2, true);
    decoStats.crates++;
}

// Barile voxel a gradini (3x3, angoli smussati, fasce in metallo)
static void placeBarrel(int x, int topY, int z) {
    if (!supportFootprint3x3(x, topY, z)) return;
    for (int dy = 0; dy <= 4; dy++) for (int dz = 0; dz <= 2; dz++) for (int dx = 0; dx <= 2; dx++) {
        if ((dy == 0 || dy == 4) && (dx == 0 || dx == 2) && (dz == 0 || dz == 2)) continue;
        uint8_t b = (dy == 1 || dy == 3) ? METAL_DARK : WOOD;
        if (dy == 4 && dx == 1 && dz == 1) b = WOOD_DARK;
        decoSet(x + dx, topY + 1 + dy, z + dz, b);
    }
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
    // casse e barili sotto il banco
    placeCrate(x0 + 1, baseY, z0 + 3);
    placeBarrel(x0 + 5, baseY, z0 + 3);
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
            if (dz == 0 && (dx == 2 || dx == 3 || dx == 9 || dx == 10) && (y == 4 || y == 5)) window = true;
            if (dz == D - 1 && (dx == 4 || dx == 5 || dx == 7 || dx == 8) && (y == 4 || y == 5)) window = true;
            if ((dx == 0 || dx == W - 1) && (dz == 4 || dz == 5 || dz == 6) && (y == 4 || y == 5)) window = true;
            if (window) { decoSet(x0 + dx, baseY + y, z0 + dz, (y == 5) ? GLASS : WINDOW_GLOW); continue; }
            uint8_t mat = corner ? WOOD_DARK : ((y == 1) ? STONE_BRICK : (((dx + dz + y) % 5 == 0) ? WOOD : PLASTER));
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
    Vector3 smokePos = { (chX + 1.0f) * CUBE_SIZE, (float)(roofY + 9) * CUBE_SIZE, (chZ + 1.0f) * CUBE_SIZE };
    staticEmitters.push_back(StaticEmitter{ smokePos, PART_SMOKE, 0.5f });
    // luci calde delle finestre (fronte e lato)
    addLight(Vector3{ (x0 + W * 0.5f) * CUBE_SIZE, (float)(baseY + 4.5f) * CUBE_SIZE, (float)(z0 - 1) * CUBE_SIZE }, Color{ 255, 206, 128, 255 }, 4.0f, 0.75f, LIGHT_WINDOW, 0.7f, 1.3f);
    addLight(Vector3{ (float)(x0 + W + 1) * CUBE_SIZE, (float)(baseY + 4.5f) * CUBE_SIZE, (z0 + 5.0f) * CUBE_SIZE }, Color{ 255, 206, 128, 255 }, 3.6f, 0.65f, LIGHT_WINDOW, 2.1f, 1.3f);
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
    for(int y=4;y<=7;y++) decoSet(cx,baseY+y,cz,METAL_DARK);
    decoSet(cx,baseY+3,cz,WOOD); decoSet(cx+1,baseY+3,cz,WOOD_DARK); decoSet(cx-1,baseY+3,cz,WOOD_DARK);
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
                decoSet(tx,baseY+y,tz,((dx+y)%4==0)?FABRIC_WHITE:CLOTH_BLUE);
            }
        }
    }
    for(int dx=-6;dx<=6;dx++) decoSet(cx+dx,baseY+9,cz,WOOD_DARK);
    decoSet(cx+4,baseY+1,cz+3,CLAY); decoSet(cx+4,baseY+2,cz+3,LEAVES_LIGHT);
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
    decoSet(cx,baseY+1,cz-2,LAVA); decoSet(cx,baseY+2,cz-2,LAVA);
    for(int y=7;y<=10;y++) decoSet(cx+2,baseY+y,cz+2,STONE_BRICK);
    addLight(Vector3{(cx+.5f)*CUBE_SIZE,(baseY+2)*CUBE_SIZE,(cz-3)*CUBE_SIZE},Color{255,150,70,255},2.6f,.8f,LIGHT_LAVA,1.2f,2.f);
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
    circleOcc(cx-5,cz,2,true); circleOcc(cx+5,cz,2,true); decoStats.landmarks++;
}
static void placeTorchPost(int x,int z,int topY,bool lamp){
    for(int y=1;y<=6;y++) decoSet(x,topY+y,z,lamp?METAL_DARK:WOOD_DARK);
    if(lamp){ decoSet(x,topY+7,z,METAL_DARK); decoSet(x,topY+8,z,LANTERN); decoSet(x,topY+9,z,METAL_DARK); }
    else { decoSet(x,topY+7,z,WOOD); decoSet(x,topY+8,z,LAVA); }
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
    // lanterne alle due testate
    const int ends[2] = { -1, len };
    for (int e = 0; e < 2; e++) {
        int tx = sx + dirX * ends[e] + px * 2, tz = sz + dirZ * ends[e] + pz * 2;
        decoSet(tx, deckY + 3, tz, LANTERN);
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
    // masso ai piedi delle rovine
    int bx = cx + 1, bz = cz + 4;
    if (terrainTopBlock(bx, bz) == SLOPE) placeBoulder(bx, bz, heightMap[mapIdx(bx, bz)], seed + 41u, 0.6f);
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
    for (int dy = 3; dy <= 13; dy++) for (int dx = -3; dx <= 3; dx++) decoSet(cx + dx, baseY + dy, cz, PORTAL);
    for (int s = -1; s <= 1; s += 2) for (int k = 0; k < 5; k++) decoSet(cx + s * 5, baseY + 3 + k, cz - 1, CRYSTAL_PURPLE);
    Vector3 pl = { (cx + 0.5f) * CUBE_SIZE, (float)(baseY + 8) * CUBE_SIZE, (cz + 0.5f) * CUBE_SIZE };
    addLight(pl, Color{ 172, 92, 255, 255 }, 7.5f, 1.15f, LIGHT_PORTAL, 0.0f, 1.6f);
    staticEmitters.push_back(StaticEmitter{ pl, PART_PORTAL, 2.6f });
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
        decoSet(bx + (int)roundf(px * side * 3.0f), ly + 1, bz + (int)roundf(pz * side * 3.0f), LANTERN);
        addLight(Vector3{ (bx + 0.5f) * CUBE_SIZE, (float)(ly + 1) * CUBE_SIZE, (bz + 0.5f) * CUBE_SIZE }, Color{ 255, 196, 108, 255 }, 3.8f, 0.95f, LIGHT_LANTERN, 2.2f, 9.0f);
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
    addLight(lavaPos, Color{ 255, 116, 40, 255 }, 5.0f, 1.0f, LIGHT_LAVA, rng.range(0.0f, 6.28f), 2.0f);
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
                placePineTree(x, z, ty, 20 + (int)rng.range(0.0f, 12.0f), seed);
            } else if (kind == 2) {
                placeOakTree(x, z, ty, 16 + (int)rng.range(0.0f, 7.0f), true, false, seed);
            } else {
                bool big = rng.f() < 0.08f;
                int h = big ? (34 + (int)rng.range(0.0f, 9.0f)) : (18 + (int)rng.range(0.0f, 10.0f));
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
                chance = (biome == BIOME_FOREST) ? 0.78f : ((biome == BIOME_CRYSTAL) ? 0.34f : 0.72f);
                if (pick < 0.34f) variant = (pick < 0.18f) ? 0 : 1;                    // erba
                else if (pick < 0.42f) variant = (uint8_t)(5 + (int)(roll * 5.0f) % 5); // fiori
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
            if (top == SLOPE && clusterBoost > 0.05f) {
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
            inst.scale = 0.82f + hash3D(x, 23, z, seed + 7111u) * 0.38f
                       + clusterBoost * 0.35f; // vegetazione alta nei cluster
            inst.phase = hash3D(x, 29, z, seed + 7113u) * 6.2831853f;
            gScatter.push_back(inst);
            if ((int)gScatter.size() >= 90000) return;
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
    if (height >= 8) placeVineStrand(x + 1, ty + height - 1, z, std::min(5, height - 3));
    circleOcc(x, z, 2, true);
}

// Cluster rovine v3: punto riconoscibile con MOLTE rovine insieme:
// rovine centrali + colonne spezzate, arco/statua, pavimento pietra muschioso,
// cristalli, torce, massi, rampicanti. Non sparse a caso sulla mappa.
static void placeRuinCluster(int cx, int cz, int baseY, uint32_t seed, Rng& rng) {
    gRuinClusters.push_back(ClusterSpot{ (float)cx, (float)cz, 34.0f });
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
static void generateDecorations(uint32_t seed, Vector2 start) {
    decoStats = DecoStats{};
    lightSources.clear();
    staticEmitters.clear();
    treeSpots.clear();
    gVegClusters.clear();
    gRuinClusters.clear();
    gBridgeSpots.clear();
    gLakeSpots.clear();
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
    // 5b) PONTI v3: solo attraversamenti veri acqua/void tra due sponde
    tryPlaceBridges(seed, rng);

    // 6) DETTAGLI NELLE GROTTE (lava, stalagmiti, cristalli, funghi)
    for (const MountainCave& cave : mountainCaves) placeCaveDetails(cave, seed);

    // 6b) CLUSTER VEGETAZIONE ALTA FITTISSIMA v3
    placeDenseVegetationClusters(seed, start, rng);
    // 7) DECORAZIONI SPARSE: alberi, cespugli, erba, fiori, rocce, cristalli, viti
    scatterNature(seed, start, rng);
    generateScatter(seed);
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
    emit("luci finte: %d (max %d nello shader)  particelle max: %d\n", (int)lightSources.size(), MAX_FAKE_LIGHTS, MAX_PARTICLES);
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
static int gParticleCursor = 0;            // prossimo slot da provare
static Rng gVfxRng = { 1u };               // generatore deterministico VFX
static float gAmbientTimer = 0.0f;         // accumulatore spawn ambientale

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

// Aggiorna le particelle attive e genera quelle nuove da emettitori e ambiente
static void updateParticles(float dt, Vector3 playerPos, uint8_t playerBiome, bool onPath, bool moving) {
    float time = (float)GetTime();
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
                p.pos.y -= 0.30f * dt;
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
            default: // PART_SPLASH: goccia che cade
                p.vel.y -= 5.0f * dt;
                p.pos.x += p.vel.x * dt; p.pos.y += p.vel.y * dt; p.pos.z += p.vel.z * dt;
                p.alpha = 0.8f * fade;
                break;
        }
    }
    if (!ENABLE_VFX) return;
    // Emettitori statici vicini al player (camino, cristalli, portale, lava, acqua)
    for (const StaticEmitter& em : staticEmitters) {
        float dx = em.pos.x - playerPos.x, dz = em.pos.z - playerPos.z;
        if (dx * dx + dz * dz > 14.0f * 14.0f) continue;
        if (gVfxRng.f() > dt * 3.5f) continue; // probabilita' proporzionale a dt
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
    if (gAmbientTimer < 0.08f) return;
    gAmbientTimer = 0.0f;
    if ((playerBiome == BIOME_MEADOW || playerBiome == BIOME_FOREST) && gVfxRng.f() < 0.75f) {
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
    for (int i = 0; i < MAX_PARTICLES; i++) {
        const Particle& p = gParticles[i];
        if (!p.active) continue;
        float dx = p.pos.x - playerPos.x, dz = p.pos.z - playerPos.z;
        if (dx * dx + dz * dz > 18.0f * 18.0f) continue; // fuori vista: non disegnata
        // Proiezione sullo schermo: centro e punto a fine lato per la dimensione in pixel
        Vector2 sc = GetWorldToScreen(p.pos, camera);
        Vector3 topWorld = { p.pos.x, p.pos.y + p.size, p.pos.z };
        Vector2 st = GetWorldToScreen(topWorld, camera);
        float side = fabsf(sc.y - st.y); // lato apparente in pixel
        if (side < 1.6f) side = 1.6f;    // minimo visibile
        if (side > 56.0f) side = 56.0f;  // massimo: mai un blocco gigante
        // Salta le particelle proiettate fuori schermo (dietro la camera o ai bordi)
        if (sc.x < -70.0f || sc.x > (float)GetScreenWidth() + 70.0f ||
            sc.y < -70.0f || sc.y > (float)GetScreenHeight() + 70.0f) continue;
        float a = std::clamp(p.alpha, 0.0f, 1.0f);
        unsigned char alpha = (unsigned char)(255.0f * a);
        if (alpha < 12) continue;
        Color base = { p.color.r, p.color.g, p.color.b, alpha };
        Color light = { (unsigned char)(p.color.r + (255 - p.color.r) * 0.35f),
                        (unsigned char)(p.color.g + (255 - p.color.g) * 0.35f),
                        (unsigned char)(p.color.b + (255 - p.color.b) * 0.35f), alpha };
        float x = sc.x - side * 0.5f, y = sc.y - side * 0.5f;
        DrawRectangleRec(Rectangle{ x, y, side, side }, base);
        // Riflesso chiaro in alto a sinistra: da' l'idea di faccia illuminata del cubetto
        float ins = std::max(1.0f, side * 0.22f);
        DrawRectangleRec(Rectangle{ x, y, side - ins, ins }, light);
        DrawRectangleRec(Rectangle{ x, y, ins, side - ins }, light);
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
        unsigned char a = emissive ? 200 : ((id == GLASS) ? 175 : ((id == WATER || id == WATER_DEEP) ? 140 : ((id == WATER_FOAM) ? 150 : ((id == VOID_PEAK || id == VOID_ROCK) ? 80 : (foliage ? 230 : 255)))));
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

static void drawVoidGradient() {
    const int width = 1920;  // render target supersampling
    const int height = 1080;
    const int strips = 96;
    const Color topColor     = { 3, 7, 18, 255 };
    const Color horizonColor = { 42, 74, 108, 255 };
    const Color bottomColor  = { 5, 12, 26, 255 };

    for (int i = 0; i < strips; i++) {
        float t = (float)i / (float)(strips - 1);
        Color color = (t < 0.58f)
            ? lerpColor(topColor, horizonColor, powf(t / 0.58f, 1.65f))
            : lerpColor(horizonColor, bottomColor, powf((t - 0.58f) / 0.42f, 1.25f));
        int y0 = (i * height) / strips;
        int y1 = ((i + 1) * height) / strips;
        DrawRectangle(0, y0, width, std::max(1, y1 - y0), color);
    }

    // Alone radiale dietro l'isola: rende il void profondo senza schiarire
    // uniformemente tutto lo schermo.
    // Il centro va passato come Vector2 (richiesto da raylib 6.2).
    float radius = std::max((float)width, (float)height) * 0.72f;
    Vector2 center = { width / 2.0f, (float)((int)(height * 0.46f)) };
    DrawCircleGradient(center, radius,
                       Color{ 82, 122, 158, 42 }, Color{ 82, 122, 158, 0 });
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
out vec3 fragPosition;
out vec3 fragNormal;
out vec4 fragColor;
void main()
{
    fragPosition = (matModel * vec4(vertexPosition, 1.0)).xyz;
    fragNormal = normalize(mat3(matModel) * vertexNormal);
    fragColor = vertexColor;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)GLSL";

static const char* FOG_FRAGMENT_SHADER = R"GLSL(
#version 330
in vec3 fragPosition;
in vec3 fragNormal;
in vec4 fragColor;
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
// Luci finte (Fase G): massimo 16 luci puntiformi vicine alla camera/player
uniform int lightCount;
uniform vec3 lightPos[16];
uniform vec3 lightColor[16];
uniform float lightRadius[16];
out vec4 finalColor;
void main()
{
    float dist = length(cameraPosition - fragPosition);
    float distanceFog = 1.0 - exp(-pow(dist * fogDensity, 2.0));
    float heightFog = 1.0 / (1.0 + exp((fragPosition.y - fogTop) * fogHeightFalloff));

    // Variazione lenta e continua della densita': veli di nebbia matematici,
    // senza texture e senza rumore casuale per pixel.
    float wisps = 1.0; // fog statica: i veli animati scintillavano in movimento

    // Il canale alpha del colore vertice distingue i materiali speciali:
    // alpha 255 = normale, alpha 200 = emissivo, alpha 140 = acqua.
    float alpha = fragColor.a;
    bool emissive = (alpha > 0.72 && alpha < 0.86);
    bool glass = (alpha > 0.62 && alpha <= 0.72);
    bool foliage = (alpha >= 0.86 && alpha < 0.97);
    bool water = (alpha > 0.45 && alpha <= 0.62);
    bool voidPeak = (alpha <= 0.45);

    // Adapter materiali v2: micro-voxel 0,5 cella, noise procedurale,
    // scanalature micropixel (normal mapping), roughness e sporco.
    vec3 N = normalize(fragNormal);
    vec3 micro = floor(fragPosition / 0.0085);
    float hash = fract(sin(dot(micro, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
    float hash2 = fract(sin(dot(floor(fragPosition / 0.034), vec3(26.651, 11.135, 83.211))) * 28001.8384);
    vec3 tang = abs(N.y) > 0.8 ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0);
    vec3 T = normalize(cross(tang, N));
    vec3 B = cross(N, T);
    vec2 grooveUv = vec2(dot(fragPosition, T), dot(fragPosition, B)) / 0.017;
    float groove = smoothstep(0.42, 0.5, abs(fract(grooveUv.x) - 0.5))
                 * smoothstep(0.42, 0.5, abs(fract(grooveUv.y) - 0.5));
    vec3 Nm = normalize(N + (T * (hash - 0.5) + B * (hash2 - 0.5)) * 0.10
                        + T * (groove - 0.5) * 0.07);
    float roughness = water || glass ? 0.12 : (emissive ? 0.35 : 0.55 + hash2 * 0.4);
    vec3 base = fragColor.rgb;
    if (!water) base *= 0.94 + hash * 0.09 + hash2 * 0.05; // noise (non acqua: scacchiera)
    base *= 0.985 + groove * 0.03;                        // scanalature
    float dirt = smoothstep(0.72, 0.95, hash2) * roughness * 0.22;
    base = mix(base, vec3(0.32, 0.24, 0.16), dirt);     // sporco roughness
    vec3 V = normalize(cameraPosition - fragPosition);
    vec3 sunDir = normalize(sunDirection);
    float diffuse = clamp(dot(Nm, sunDir), 0.0, 1.0);
    float ao = 0.82 + 0.18 * clamp(N.y * 0.5 + 0.5, 0.0, 1.0); // AO adapter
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
            shadow = mix(0.55, 1.0, lit / 9.0);
        }
    }
    base *= ao * (0.88 + diffuse * 0.20 * shadow);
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
        float w1 = sin(wp.x * 340.0 + time * 1.9) + sin(wp.y * 290.0 - time * 1.5);
        float w2 = sin((wp.x + wp.y) * 210.0 - time * 2.4);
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
            float ca = sin(cp.x + time * 1.7) * sin(cp.y - time * 1.3)
                     + sin((cp.x + cp.y) * 0.7 - time * 2.1);
            ca = pow(clamp(ca * 0.33 + 0.5, 0.0, 1.0), 8.0);
            base += vec3(0.45, 0.75, 0.85) * ca * 0.10;
            // schiuma bordo: bianco pulsante, niente taglio netto
            float foamPulse = 0.75 + 0.25 * sin(time * 2.2 + wp.x * 180.0 + wp.y * 150.0);
            base = mix(base, vec3(0.88, 0.95, 0.98), foamMat * foamPulse * 0.62);
        } else {
            // pareti cascata/colonne: striature verticali che scorrono
            float streak = 0.5 + 0.5 * sin(wp.x * 420.0 + wp.y * 420.0 + fragPosition.y * 60.0 - time * 6.0);
            base = mix(base * 0.8, vec3(0.75, 0.90, 0.98), streak * 0.35 + foamMat * 0.4);
        }
    }
    if (foliage || emissive) {
        // Subsurface scattering approssimato: trasmissione in controluce
        float sss = pow(clamp(dot(V, -sunDir), 0.0, 1.0), 3.0);
        base += fragColor.rgb * sss * (foliage ? 0.22 : 0.30);
    }

    vec3 lit = base;
    if (emissive) {
        // I materiali emissivi non ricevono ombra: restano luminosi e leggibili
        lit = base * 1.12 + vec3(0.04);
    } else {
        // Bagliori colorati localizzati delle luci finte (somma additiva)
        vec3 acc = vec3(0.0);
        for (int i = 0; i < 16; i++) {
            if (i >= lightCount) break;
            vec3 d = lightPos[i] - fragPosition;
            float dl = length(d);
            float att = clamp(1.0 - dl / max(lightRadius[i], 0.001), 0.0, 1.0);
            att = att * att * att;
            acc += lightColor[i] * att;
        }
        lit = base * (1.0 + acc * 0.16);
    }
    lit = min(lit, vec3(1.0));

    // Stesso gradiente matematico dello sfondo void (render target
    // 1920x1080): la nebbia deve sfumare verso quel colore, non verso un
    // azzurro piatto, altrimenti la silhouette dei coni resta visibile.
    vec2 screenUv = gl_FragCoord.xy / vec2(1920.0, 1080.0);
    float bgT = 1.0 - screenUv.y;
    vec3 bgTop = vec3(3.0, 7.0, 18.0) / 255.0;
    vec3 bgHorizon = fogColor;
    vec3 bgBottom = vec3(5.0, 12.0, 26.0) / 255.0;
    vec3 background = (bgT < 0.58)
        ? mix(bgTop, bgHorizon, pow(bgT / 0.58, 1.65))
        : mix(bgHorizon, bgBottom, pow((bgT - 0.58) / 0.42, 1.25));
    float haloDist = length((screenUv - vec2(0.5, 0.54)) * vec2(1920.0, 1080.0));
    float halo = clamp(1.0 - haloDist / 1382.0, 0.0, 1.0) * (42.0 / 255.0);
    background = mix(background, vec3(82.0, 122.0, 158.0) / 255.0, halo);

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
    finalColor = vec4(color, 1.0);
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
    float sway = sin(time * 2.1 + vertexTexCoord.x
                     + base.x * 13.0 + base.z * 9.0) * 0.010;
    pos.x += sway * bendAmt;
    pos.z += sway * 0.6 * bendAmt;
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
out vec4 finalColor;
void main()
{
    float dist = length(cameraPosition - fragPosition);
    float fog = clamp(1.0 - exp(-pow(dist * 0.035, 2.0)), 0.0, 0.98);
    fog = max(fog, smoothstep(3.8, 5.9, dist));
    vec3 color = mix(fragColor.rgb, vec3(42.0, 74.0, 108.0) / 255.0, fog);
    finalColor = vec4(color, 1.0);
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
    auto B=[&](float x,float y,float z,float sx,float sy,float sz,Color c,float sway){
        out.push_back(ScatterBox{x,y,z,sx,sy,sz,c,sway}); };
    Color g1={86,166,62,255}, g2={116,190,76,255}, g3={58,128,52,255};
    Color stem={62,128,54,255}, wood={122,86,54,255}, stone={140,140,138,255};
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
        for (const ScatterBox& b : boxes) {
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
// Entry point
// ----------------------------------------------------------------------------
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
    }
    const bool autotest = autotestFrames > 0;

    // MSAA 4x: senza, i bordi dei voxel da pochi pixel scintillano in movimento
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(1280, 720, "Voxel - Sagoma Organica + Third Person");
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
        }
        if (haveSpot) {
            for (int a = 0; a < 16 && !autotestSpotView; a++) {
                float ang = 0.785f + (float)a * 0.3927f;
                int x = (int)(spot.x + cosf(ang) * off), z = (int)(spot.y + sinf(ang) * off);
                if (x < 40 || x >= WORLD_X - 40 || z < 40 || z >= WORLD_Z - 40) continue;
                size_t idx = mapIdx(x, z);
                if (shapeMask[idx] < 0.86f || terrainTopBlock(x, z) != SLOPE) continue;
                bool clear = true;
                for (int dz2 = -5; dz2 <= 5 && clear; dz2++) for (int dx2 = -5; dx2 <= 5; dx2++)
                    if (decoOccupancy[mapIdx(x + dx2, z + dz2)]) clear = false;
                if (!clear) continue;
                startNode = Vector2{(float)x, (float)z};
                autotestSpawnHeight = heightMap[idx];
                autotestSpotView = true;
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
        float fogColor[3] = { 42.0f / 255.0f, 74.0f / 255.0f, 108.0f / 255.0f };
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

    // Camera isometrica: inclinazione fissa e yaw indipendente dal player.
    // Il movimento e' relativo alla camera, come in un dungeon isometrico;
    // il personaggio ruota verso la direzione in cui si muove.
    float cameraYaw = CAMERA_INITIAL_YAW;
    float cameraDistance = (autotest && autotestView && strcmp(autotestView, "cave") == 0)
        ? 0.85f : CAMERA_INITIAL_DISTANCE;
    Vector3 cameraTarget = { player.position.x, player.position.y + PLAYER_CUBE_SIZE, player.position.z };

    Camera3D camera = { 0 };
    float initialCosPitch = cosf(CAMERA_PITCH);
    camera.position = {
        cameraTarget.x - sinf(cameraYaw) * initialCosPitch * cameraDistance,
        cameraTarget.y + sinf(CAMERA_PITCH) * cameraDistance,
        cameraTarget.z + cosf(cameraYaw) * initialCosPitch * cameraDistance
    };
    camera.target   = cameraTarget;
    camera.up       = { 0.0f, 1.0f, 0.0f };
    camera.fovy     = 36.0f; // prospettiva contenuta, lettura piu' isometrica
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
        if (autotest) {
            auto nowTick = std::chrono::high_resolution_clock::now();
            double frameMs = std::chrono::duration<double, std::milli>(nowTick - autotestLastTick).count();
            autotestLastTick = nowTick;
            if (autotestFrame > 5) { // scarta i primi frame (caricamento mesh)
                autotestFrameMsTotal += frameMs;
                autotestFrameMsMax = std::max(autotestFrameMsMax, frameMs);
            }
            dt = 1.0f / 60.0f; // movimento deterministico nel confronto prima/dopo
        } else {
            // Clamp dt: un frame lento non deve far saltare player e camera
            dt = std::min(dt, 1.0f / 30.0f);
        }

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
        if (autotest && autotestView && (strcmp(autotestView, "cave") == 0 || strcmp(autotestView, "grove") == 0 || strcmp(autotestView, "ruins") == 0 || strcmp(autotestView, "bridge") == 0 || strcmp(autotestView, "water") == 0)) {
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
            ? 0.85f : CAMERA_MIN_DISTANCE;
        cameraDistance = std::clamp(cameraDistance - zoomInput * CAMERA_ZOOM_SPEED * dt,
                                    minCameraDistance, CAMERA_MAX_DISTANCE);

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
        float targetSpeed = hypotf(targetVelocity.x, targetVelocity.y);
        if (targetSpeed > PLAYER_MOVE_SPEED) {
            targetVelocity.x *= PLAYER_MOVE_SPEED / targetSpeed;
            targetVelocity.y *= PLAYER_MOVE_SPEED / targetSpeed;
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
        if (!caveView && groundHeightAtWorld(player.position.x, player.position.z, groundY)) {
            player.position.y = groundY;
        }

        // --- Camera isometrica centrata sul personaggio (ammorbidita) ---
        // Altezza visiva del player: segue il terreno senza scatti di un voxel
        float visualBlend = 1.0f - expf(-14.0f * dt);
        playerVisualY += (player.position.y - playerVisualY) * visualBlend;
        if (fabsf(player.position.y - playerVisualY) > 0.25f) playerVisualY = player.position.y;

        cameraTarget = { player.position.x, playerVisualY + PLAYER_CUBE_SIZE, player.position.z };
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

        // Collisione camera: senza, la camera entrava in terreno, alberi e
        // case e il near plane tagliava la scena a fette diagonali (uno dei
        // glitch in movimento). Campiono il segmento target->camera e
        // accorcio la distanza prima del primo voxel solido.
        {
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
        {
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
            int pcx = std::clamp((int)(player.position.x / CUBE_SIZE), 0, WORLD_X - 1);
            int pcz = std::clamp((int)(player.position.z / CUBE_SIZE), 0, WORLD_Z - 1);
            uint8_t pBiome = biomeMap[mapIdx(pcx, pcz)];
            bool onPath = pathMask[mapIdx(pcx, pcz)] > 0.5f;
            bool moving = hypotf(player.velocity.x, player.velocity.y) > 0.4f;
            updateParticles(dt, player.position, pBiome, onPath, moving);
        }

        // --- Luci finte: scelgo le MAX_FAKE_LIGHTS (16) piu' vicine al player ---
        if (fogShader.id != 0 && !lightSources.empty()) {
            lightDist2.resize(lightSources.size());
            for (size_t i = 0; i < lightSources.size(); i++) {
                float dx = lightSources[i].pos.x - player.position.x;
                float dy = lightSources[i].pos.y - player.position.y;
                float dz = lightSources[i].pos.z - player.position.z;
                lightDist2[i] = dx * dx + dy * dy + dz * dz;
            }
            float lPos[MAX_FAKE_LIGHTS * 3] = { 0.0f };
            float lCol[MAX_FAKE_LIGHTS * 3] = { 0.0f };
            float lRad[MAX_FAKE_LIGHTS] = { 0.0f };
            int lCount = 0;
            float now = (float)GetTime();
            for (int k = 0; k < MAX_FAKE_LIGHTS; k++) {
                int best = -1; float bestD = 1e18f;
                for (size_t i = 0; i < lightSources.size(); i++) {
                    if (lightDist2[i] < bestD) { bestD = lightDist2[i]; best = (int)i; }
                }
                if (best < 0) break;
                lightDist2[best] = 1e30f; // gia' scelta
                const LightSource& src = lightSources[best];
                // Flicker/pulsazione deterministica in base al tipo di luce
                float mod = 1.0f; // niente flicker: stabilita temporale
                float s = src.intensity * mod;
                lPos[k * 3 + 0] = src.pos.x; lPos[k * 3 + 1] = src.pos.y; lPos[k * 3 + 2] = src.pos.z;
                lCol[k * 3 + 0] = (float)src.color.r / 255.0f * s;
                lCol[k * 3 + 1] = (float)src.color.g / 255.0f * s;
                lCol[k * 3 + 2] = (float)src.color.b / 255.0f * s;
                lRad[k] = src.radius;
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
            float shaderTime = (float)GetTime();
            if (fogCameraLoc >= 0)
                SetShaderValue(fogShader, fogCameraLoc, cameraPos, SHADER_UNIFORM_VEC3);
            if (fogTimeLoc >= 0)
                SetShaderValue(fogShader, fogTimeLoc, &shaderTime, SHADER_UNIFORM_FLOAT);
        }

        // Sole lento dinamico + shadow map morbida (PCF nello shader)
        float sunAngle = 0.7f + (float)GetTime() * 0.01f;
        Vector3 sunDir = Vector3Normalize(Vector3{ cosf(sunAngle)*0.55f, 0.85f, sinf(sunAngle)*0.45f });
        if (fogSunLoc >= 0) { float sd[3]={sunDir.x,sunDir.y,sunDir.z};
            SetShaderValue(fogShader, fogSunLoc, sd, SHADER_UNIFORM_VEC3); }
        if (scatterTimeLoc >= 0) { float t=(float)GetTime();
            SetShaderValue(scatterShader, scatterTimeLoc, &t, SHADER_UNIFORM_FLOAT); }
        if (scatterCameraLoc >= 0) { float cp[3]={player.position.x,player.position.y,player.position.z};
            SetShaderValue(scatterShader, scatterCameraLoc, cp, SHADER_UNIFORM_VEC3); }
        {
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
                    }
                EndMode3D();
            EndTextureMode();
            Matrix lightVP = MatrixMultiply(lightProj, lightView);
            if (fogLightVPLoc >= 0) SetShaderValueMatrix(fogShader, fogLightVPLoc, lightVP);
            if (fogShadowMapLoc >= 0) SetShaderValueTexture(fogShader, fogShadowMapLoc, shadowRT.texture);
            if (fogShadowEnabledLoc >= 0) { int en=1;
                SetShaderValue(fogShader, fogShadowEnabledLoc, &en, SHADER_UNIFORM_INT); }
        }
        BeginTextureMode(renderTarget);
            ClearBackground(BLACK); // pulisce anche il depth del render target
            drawVoidGradient();

            BeginMode3D(camera);
                // Disegno solo i chunk entro la distanza utile e nel cono di
                // vista: prima erano tutti (10.400 draw call a chunk 16).
                {
                    Vector3 camForward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
                    float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
                    drawnChunksLastFrame = 0;
                    drawnVerticesLastFrame = 0;
                    for (int cz = 0; cz < CHUNKS_Z; cz++) {
                        for (int cx = 0; cx < CHUNKS_X; cx++) {
                            const Chunk& ch = getChunk(cx, cz);
                            if (!ch.hasMesh) continue;
                            Vector3 center = {
                                (cx + 0.5f) * chunkWorld,
                                player.position.y,
                                (cz + 0.5f) * chunkWorld
                            };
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
                            drawnChunksLastFrame++;
                            drawnVerticesLastFrame += ch.vertexCount;
                        }
                    }
                }

                // Scatter leggero: culling chunk 2,15 unita', LOD+vento in shader
                {
                    float chunkWorld = CHUNK_SIZE * CUBE_SIZE;
                    gScatterDrawnInstances = 0; gScatterDrawnVertices = 0;
                    for (int cz=0;cz<CHUNKS_Z;cz++) for(int cx=0;cx<CHUNKS_X;cx++){
                        size_t si=(size_t)cz*CHUNKS_X+cx;
                        if(scatterMeshes[si].vertexCount==0) continue;
                        float dx=(cx+.5f)*chunkWorld-player.position.x;
                        float dz=(cz+.5f)*chunkWorld-player.position.z;
                        if(dx*dx+dz*dz>2.3f*2.3f) continue;
                        DrawMesh(scatterMeshes[si], scatterMaterial, MatrixIdentity());
                        gScatterDrawnInstances += scatterChunkInstances[si];
                        gScatterDrawnVertices += scatterMeshes[si].vertexCount;
                    }
                }
                // Personaggio: due cubi blu impilati, uno sopra l'altro,
                // ognuno grande il doppio di un cubo della terra
                Vector3 bottomCubeCenter = { player.position.x, playerVisualY + PLAYER_CUBE_SIZE * 0.5f, player.position.z };
                Vector3 topCubeCenter    = { player.position.x, playerVisualY + PLAYER_CUBE_SIZE * 1.5f, player.position.z };
                DrawCube(bottomCubeCenter, PLAYER_CUBE_SIZE, PLAYER_CUBE_SIZE, PLAYER_CUBE_SIZE, BLUE);
                DrawCube(topCubeCenter,    PLAYER_CUBE_SIZE, PLAYER_CUBE_SIZE, PLAYER_CUBE_SIZE, BLUE);
            EndMode3D();

            // Particelle VFX: quadratini voxel colorati proiettati in 2D sopra la scena 3D
            BeginBlendMode(BLEND_ALPHA);
            drawParticles(player.position, camera);
            EndBlendMode();

            DrawFPS(10, 10);
            DrawText("F1: colori tecnici / artistici", 10, 34, 18, RAYWHITE);
        EndTextureMode();
        BeginDrawing();
            DrawTexturePro(renderTarget.texture,
                Rectangle{ 0.0f, 0.0f, 1920.0f, -1080.0f },
                Rectangle{ 0.0f, 0.0f, 1280.0f, 720.0f },
                Vector2{ 0.0f, 0.0f }, 0.0f, WHITE);
        EndDrawing();

        if (autotest) {
            autotestFrame++;
            if (autotestFramesPrefix && autotestFrame > 30 && (autotestFrame % 3) == 0) {
                char framePath[512];
                snprintf(framePath, sizeof(framePath), "%s%04d.png", autotestFramesPrefix, autotestFrame);
                TakeScreenshot(framePath);
            }
            if (autotestFrame >= autotestFrames) {
                if (autotestShot) TakeScreenshot(autotestShot);
                int measured = std::max(1, autotestFrame - 6);
                double avgMs = autotestFrameMsTotal / (double)measured;
                printf("AUTOTEST frames=%d avg_frame_ms=%.2f max_frame_ms=%.2f fps=%.1f drawn_chunks=%d drawn_vertices=%ld player=%.3f,%.3f,%.3f\n",
                       autotestFrame, avgMs, autotestFrameMsMax,
                       avgMs > 0.0 ? 1000.0 / avgMs : 0.0, drawnChunksLastFrame,
                       drawnVerticesLastFrame,
                       player.position.x, player.position.y, player.position.z);
                fflush(stdout);
                break;
            }
        }
    }

    // Pulizia: libero le mesh, il materiale e chiudo la finestra
    for (auto& ch : chunks) {
        if (ch.hasMesh) UnloadMesh(ch.mesh);
    }

    // Niente UnloadMaterial: material.shader e' fogShader, scaricarli
    // entrambi era un double free alla chiusura.
    if (fogShader.id != 0) UnloadShader(fogShader);
    CloseWindow();
    return 0;
}
