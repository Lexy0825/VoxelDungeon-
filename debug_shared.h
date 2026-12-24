// debug_shared.h
// Formato dei file condivisi tra il gioco (main.cpp) e la finestra di debug
// (debug_view.cpp). Il gioco scrive lo stato; la finestra di debug lo legge.

#pragma once

#include <cstdint>
#include <chrono>
#include <fstream>

// Firme dei file per riconoscere dati validi
constexpr uint32_t DEBUG_MAP_MAGIC   = 0x4442474Du; // mappa di debug
constexpr uint32_t DEBUG_STATE_MAGIC = 0x53544247u; // stato di debug

// Ogni campione della mappa di debug copre questo numero di celle gioco
constexpr int DEBUG_SAMPLE_STEP = 8;

// Celle per lato di un chunk (deve coincidere con CHUNK_SIZE di main.cpp)
constexpr int DEBUG_CHUNK_CELLS = 32;

// Nomi dei file nella cartella di lavoro
constexpr const char* DEBUG_MAP_FILE   = "debug_map.bin";
constexpr const char* DEBUG_STATE_FILE = "debug_state.bin";

// Intestazione del file mappa (seguita da altezze uint16 e colori uint8)
struct DebugMapHeader {
    uint32_t magic;
    int32_t  width;       // numero di campioni lungo X
    int32_t  height;      // numero di campioni lungo Z
    int32_t  stepCells;   // celle gioco per campione
    float    cubeSize;    // dimensione di un voxel nel mondo
    float    worldWidth;  // larghezza del mondo in unita'
    float    worldDepth;  // profondita' del mondo in unita'
};

// Intestazione del file di stato dinamico (seguita da uno stato per chunk)
struct DebugStateHeader {
    uint32_t magic;
    uint64_t timestampMs;     // orologio dell'ultimo aggiornamento
    int32_t  chunkCountX;
    int32_t  chunkCountZ;
    int32_t  renderedChunks;  // chunk con mesh pronta
    int32_t  dirtyChunks;     // chunk in coda di ricostruzione
    float    playerX;
    float    playerY;
    float    playerZ;
    float    playerYaw;
};

// Stati possibili di un chunk nel file di stato
enum DebugChunkState : uint8_t {
    DEBUG_CHUNK_EMPTY   = 0, // nessuna mesh
    DEBUG_CHUNK_RENDER  = 1, // mesh pronta e renderizzata
    DEBUG_CHUNK_DIRTY   = 2  // in coda di ricostruzione
};

// Ora corrente in millisecondi (stessa base in entrambi i processi)
inline uint64_t debugNowMs() {
    using namespace std::chrono;
    return (uint64_t)duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}
