// debug_view.cpp
// Finestra di debug separata: vista 3D dall'alto della mappa del gioco.
// Mostra:
//   - terreno semplificato con gli stessi colori del gioco
//   - chunk renderizzati (verde), in coda (arancione), non renderizzati (rosso)
//   - posizione e direzione del personaggio (blu/giallo)
// Legge i file scritti da main.cpp nella stessa cartella ed esce quando il gioco si chiude.

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <GL/gl.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
#include <fstream>
#include <algorithm>
#include <string>

#include "debug_shared.h"

// Dimensione della finestra (area client)
static const int DEBUG_WIN_W = 600;
static const int DEBUG_WIN_H = 450;

static bool g_running = true;

// Stato della mappa letta dal file
struct MapData {
    int width = 0;
    int height = 0;
    float cubeSize = 0.04f;
    float worldWidth = 0.0f;
    float worldDepth = 0.0f;
    float maxHeight = 0.0f;
    std::vector<uint16_t> heights;
    std::vector<uint8_t>  colors;
};

// Legge il file della mappa salvato dal gioco
static bool readMapData(const char* path, MapData& map) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;

    DebugMapHeader header = {};
    in.read((char*)&header, sizeof(header));
    if (!in || header.magic != DEBUG_MAP_MAGIC) return false;
    if (header.width <= 1 || header.height <= 1) return false;

    map.width = header.width;
    map.height = header.height;
    map.cubeSize = header.cubeSize;
    map.worldWidth = header.worldWidth;
    map.worldDepth = header.worldDepth;
    map.heights.resize((size_t)map.width * map.height);
    map.colors.resize((size_t)map.width * map.height);
    in.read((char*)map.heights.data(), (std::streamsize)(map.heights.size() * sizeof(uint16_t)));
    in.read((char*)map.colors.data(), (std::streamsize)map.colors.size());
    if (!in) return false;

    // Altezza massima in unita' mondo (serve per inquadrare la mappa)
    uint16_t maxVoxelHeight = 0;
    for (uint16_t h : map.heights) maxVoxelHeight = std::max(maxVoxelHeight, h);
    map.maxHeight = maxVoxelHeight * map.cubeSize;
    return true;
}

// Legge il file di stato dinamico (chunk e personaggio)
static bool readState(const char* path, DebugStateHeader& header, std::vector<uint8_t>& chunkStates) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;

    in.read((char*)&header, sizeof(header));
    if (!in || header.magic != DEBUG_STATE_MAGIC) return false;
    int count = header.chunkCountX * header.chunkCountZ;
    if (count <= 0 || count > 200000) return false;

    chunkStates.resize((size_t)count);
    in.read((char*)chunkStates.data(), (std::streamsize)chunkStates.size());
    return (bool)in;
}

// Colore del blocco (stessi colori del gioco)
static void blockColor(uint8_t id, float& r, float& g, float& b) {
    switch (id) {
        case 1: r = 0.85f; g = 0.15f; b = 0.15f; break; // rosso sentiero
        case 2: r = 0.15f; g = 0.80f; b = 0.25f; break; // verde
        case 3: r = 0.95f; g = 0.85f; b = 0.15f; break; // giallo
        case 4: r = 0.90f; g = 0.50f; b = 0.10f; break; // arancione
        default: r = 0.05f; g = 0.05f; b = 0.05f; break;
    }
}

// Crea la display list OpenGL del terreno semplificato (una volta sola)
static GLuint buildTerrainList(const MapData& map) {
    GLuint list = glGenLists(1);
    if (list == 0) return 0;

    const float stepWorld = DEBUG_SAMPLE_STEP * map.cubeSize;

    glNewList(list, GL_COMPILE);
    glBegin(GL_QUADS);
    for (int j = 0; j + 1 < map.height; j++) {
        for (int i = 0; i + 1 < map.width; i++) {
            size_t idx00 = (size_t)j * map.width + i;
            size_t idx10 = (size_t)j * map.width + (i + 1);
            size_t idx01 = (size_t)(j + 1) * map.width + i;
            size_t idx11 = (size_t)(j + 1) * map.width + (i + 1);

            uint16_t h00 = map.heights[idx00];
            uint16_t h10 = map.heights[idx10];
            uint16_t h01 = map.heights[idx01];
            uint16_t h11 = map.heights[idx11];
            if (h00 == 0 && h10 == 0 && h01 == 0 && h11 == 0) continue; // void

            // Colore: uso il primo campione del quad con un colore valido
            uint8_t colId = map.colors[idx00];
            if (colId == 0) colId = map.colors[idx10];
            if (colId == 0) colId = map.colors[idx01];
            if (colId == 0) colId = map.colors[idx11];
            if (colId == 0) continue;

            float r, g, b;
            blockColor(colId, r, g, b);
            glColor3f(r, g, b);

            // Coordinate dei 4 angoli del quad (in unita' mondo)
            float x0 = (i * DEBUG_SAMPLE_STEP + DEBUG_SAMPLE_STEP * 0.5f) * map.cubeSize;
            float z0 = (j * DEBUG_SAMPLE_STEP + DEBUG_SAMPLE_STEP * 0.5f) * map.cubeSize;
            float x1 = x0 + stepWorld;
            float z1 = z0 + stepWorld;

            glVertex3f(x0, h00 * map.cubeSize, z0);
            glVertex3f(x1, h10 * map.cubeSize, z0);
            glVertex3f(x1, h11 * map.cubeSize, z1);
            glVertex3f(x0, h01 * map.cubeSize, z1);
        }
    }
    glEnd();
    glEndList();
    return list;
}

// Stabilisce quali chunk contengono terra (servono per disegnare l'overlay)
static std::vector<uint8_t> buildChunkHasLand(const MapData& map, int chunkCountX, int chunkCountZ) {
    std::vector<uint8_t> hasLand((size_t)chunkCountX * chunkCountZ, 0);

    for (int cz = 0; cz < chunkCountZ; cz++) {
        for (int cx = 0; cx < chunkCountX; cx++) {
            int cellX0 = cx * DEBUG_CHUNK_CELLS;
            int cellX1 = (cx + 1) * DEBUG_CHUNK_CELLS - 1;
            int cellZ0 = cz * DEBUG_CHUNK_CELLS;
            int cellZ1 = (cz + 1) * DEBUG_CHUNK_CELLS - 1;

            int i0 = std::clamp(cellX0 / DEBUG_SAMPLE_STEP, 0, map.width - 1);
            int i1 = std::clamp(cellX1 / DEBUG_SAMPLE_STEP, 0, map.width - 1);
            int j0 = std::clamp(cellZ0 / DEBUG_SAMPLE_STEP, 0, map.height - 1);
            int j1 = std::clamp(cellZ1 / DEBUG_SAMPLE_STEP, 0, map.height - 1);

            bool any = false;
            for (int j = j0; j <= j1 && !any; j++) {
                for (int i = i0; i <= i1; i++) {
                    if (map.heights[(size_t)j * map.width + i] > 0) {
                        any = true;
                        break;
                    }
                }
            }
            hasLand[(size_t)cz * chunkCountX + cx] = any ? 1 : 0;
        }
    }
    return hasLand;
}

// Disegna l'overlay dei chunk (stato di rendering) e il personaggio
static void drawDebugOverlay(const MapData& map, const DebugStateHeader& state,
                             const std::vector<uint8_t>& chunkStates,
                             const std::vector<uint8_t>& chunkHasLand) {
    // Overlay chunk: niente depth test, cosi' i colori restano visibili
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    const float chunkWorld = DEBUG_CHUNK_CELLS * map.cubeSize;
    const float halfSize = chunkWorld * 0.5f - 0.02f;

    glBegin(GL_QUADS);
    for (int cz = 0; cz < state.chunkCountZ; cz++) {
        for (int cx = 0; cx < state.chunkCountX; cx++) {
            size_t chunkIdx = (size_t)cz * state.chunkCountX + cx;
            if (chunkIdx >= chunkStates.size() || chunkIdx >= chunkHasLand.size()) continue;
            if (!chunkHasLand[chunkIdx]) continue; // salto chunk completamente vuoti

            uint8_t s = chunkStates[chunkIdx];
            if (s == DEBUG_CHUNK_RENDER)      glColor4f(0.10f, 0.90f, 0.20f, 0.28f); // renderizzato: verde
            else if (s == DEBUG_CHUNK_DIRTY)  glColor4f(1.00f, 0.55f, 0.00f, 0.35f); // in coda: arancione
            else                              glColor4f(0.90f, 0.10f, 0.10f, 0.18f); // non renderizzato: rosso

            // Centro del chunk in coordinate mondo
            float cxWorld = (cx * DEBUG_CHUNK_CELLS + DEBUG_CHUNK_CELLS * 0.5f) * map.cubeSize;
            float czWorld = (cz * DEBUG_CHUNK_CELLS + DEBUG_CHUNK_CELLS * 0.5f) * map.cubeSize;

            // Altezza del terreno nel campione piu' vicino al centro del chunk
            int sampleI = std::clamp((cx * DEBUG_CHUNK_CELLS + DEBUG_CHUNK_CELLS / 2) / DEBUG_SAMPLE_STEP, 0, map.width - 1);
            int sampleJ = std::clamp((cz * DEBUG_CHUNK_CELLS + DEBUG_CHUNK_CELLS / 2) / DEBUG_SAMPLE_STEP, 0, map.height - 1);
            float y = map.heights[(size_t)sampleJ * map.width + sampleI] * map.cubeSize + 0.12f;

            glVertex3f(cxWorld - halfSize, y, czWorld - halfSize);
            glVertex3f(cxWorld + halfSize, y, czWorld - halfSize);
            glVertex3f(cxWorld + halfSize, y, czWorld + halfSize);
            glVertex3f(cxWorld - halfSize, y, czWorld + halfSize);
        }
    }
    glEnd();

    // Personaggio: linea blu verticale + freccia gialla della direzione
    float px = state.playerX;
    float pz = state.playerZ;
    float py = state.playerY;
    glLineWidth(5.0f);
    glBegin(GL_LINES);
    glColor4f(0.20f, 0.40f, 1.00f, 1.0f);
    glVertex3f(px, py, pz);
    glVertex3f(px, py + 1.0f, pz);
    // direzione: nel gioco avanti = (sin(yaw), -cos(yaw))
    glColor4f(1.00f, 0.95f, 0.20f, 1.0f);
    glVertex3f(px, py + 0.6f, pz);
    glVertex3f(px + sinf(state.playerYaw) * 1.0f, py + 0.6f, pz - cosf(state.playerYaw) * 1.0f);
    glEnd();
    glLineWidth(1.0f);

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}

// Gestione messaggi della finestra
static LRESULT CALLBACK debugWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (msg == WM_CLOSE || msg == WM_DESTROY) {
        g_running = false;
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

// Entry point Windows (nessuna console)
int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int) {
    // 1) Creo la finestra Win32
    WNDCLASSA wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = debugWndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.lpszClassName = "DebugMap3DWindow";
    RegisterClassA(&wc);

    RECT rect = { 0, 0, DEBUG_WIN_W, DEBUG_WIN_H };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowA("DebugMap3DWindow", "Debug Mappa 3D",
                              WS_OVERLAPPEDWINDOW | WS_VISIBLE,
                              CW_USEDEFAULT, CW_USEDEFAULT,
                              rect.right - rect.left, rect.bottom - rect.top,
                              NULL, NULL, hInstance, NULL);
    if (!hwnd) return 1;

    // 2) Creo il contesto OpenGL della finestra
    HDC hdc = GetDC(hwnd);
    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 24;
    pfd.cDepthBits = 24;
    pfd.iLayerType = PFD_MAIN_PLANE;

    int pixelFormat = ChoosePixelFormat(hdc, &pfd);
    if (pixelFormat == 0) return 1;
    SetPixelFormat(hdc, pixelFormat, &pfd);
    HGLRC hrc = wglCreateContext(hdc);
    if (!hrc) return 1;
    wglMakeCurrent(hdc, hrc);

    // 3) Stato del lettore dei file condivisi
    MapData map;
    bool mapReady = false;
    GLuint terrainList = 0;

    DebugStateHeader state = {};
    std::vector<uint8_t> chunkStates;
    std::vector<uint8_t> chunkHasLand;
    bool stateValid = false;

    const uint64_t startMs = debugNowMs();
    const uint64_t staleTimeoutMs = 3000;  // se il gioco non aggiorna per 3s, esco
    const uint64_t startupTimeoutMs = 15000;
    uint64_t lastTitleMs = 0;

    // 4) Ciclo di disegno
    while (g_running) {
        // Messaggi della finestra
        MSG msg;
        while (PeekMessage(&msg, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessage(&msg);
            if (msg.message == WM_QUIT) g_running = false;
        }
        if (!g_running) break;

        // Leggo la mappa una volta quando disponibile
        if (!mapReady) {
            if (readMapData(DEBUG_MAP_FILE, map)) {
                terrainList = buildTerrainList(map);
                mapReady = (terrainList != 0);
            }
        }

        // Leggo lo stato dinamico (chunk + personaggio)
        stateValid = readState(DEBUG_STATE_FILE, state, chunkStates);
        if (stateValid && mapReady) {
            if (chunkHasLand.empty()) {
                chunkHasLand = buildChunkHasLand(map, state.chunkCountX, state.chunkCountZ);
            }
            // Se il gioco si e' chiuso (stato fermo) chiudo anche questa finestra
            uint64_t now = debugNowMs();
            if (now > state.timestampMs && now - state.timestampMs > staleTimeoutMs) {
                g_running = false;
                break;
            }
        } else {
            // All'avvio aspetto il gioco; se non arriva nulla, esco
            if (!mapReady && debugNowMs() - startMs > startupTimeoutMs) {
                g_running = false;
                break;
            }
        }

        // Disegno
        RECT client;
        GetClientRect(hwnd, &client);
        int winW = client.right - client.left;
        int winH = client.bottom - client.top;
        if (winW < 1) winW = 1;
        if (winH < 1) winH = 1;

        glViewport(0, 0, winW, winH);
        glClearColor(0.04f, 0.04f, 0.07f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if (mapReady) {
            // Inquadratura dall'alto: mappa intera visibile, inclinata per mostrare il rilievo
            const float aspect = (float)winW / (float)winH;
            const float tiltDeg = 65.0f;
            const float tiltRad = tiltDeg * 3.14159265f / 180.0f;

            float worldHalfW = map.worldWidth * 0.5f;
            float worldHalfD = map.worldDepth * 0.5f;
            float halfH = std::max(worldHalfD * sinf(tiltRad) + map.maxHeight * cosf(tiltRad),
                                   worldHalfW / aspect) * 1.08f;
            float halfW = halfH * aspect;

            glMatrixMode(GL_PROJECTION);
            glLoadIdentity();
            glOrtho(-halfW, halfW, -halfH, halfH, -300.0, 300.0);

            glMatrixMode(GL_MODELVIEW);
            glLoadIdentity();
            // Rotazione attorno a X: guardo la mappa dall'alto con un'inclinazione 3D
            glRotatef(tiltDeg, 1.0f, 0.0f, 0.0f);
            glTranslatef(-map.worldWidth * 0.5f, 0.0f, -map.worldDepth * 0.5f);

            glEnable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);

            // Terreno
            glCallList(terrainList);

            // Chunk e personaggio
            if (stateValid && !chunkHasLand.empty()) {
                drawDebugOverlay(map, state, chunkStates, chunkHasLand);
            }
        }

        SwapBuffers(hdc);

        // Titolo con contatori aggiornati una volta al secondo
        uint64_t now = debugNowMs();
        if (stateValid && now - lastTitleMs > 1000) {
            lastTitleMs = now;
            char title[160];
            snprintf(title, sizeof(title),
                     "Debug Mappa 3D - chunk con mesh: %d, in coda: %d, totali: %d",
                     state.renderedChunks, state.dirtyChunks,
                     state.chunkCountX * state.chunkCountZ);
            SetWindowTextA(hwnd, title);
        }

        Sleep(16);
    }

    // Pulizia risorse OpenGL e finestra
    if (terrainList != 0) glDeleteLists(terrainList, 1);
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(hrc);
    ReleaseDC(hwnd, hdc);
    DestroyWindow(hwnd);
    return 0;
}
