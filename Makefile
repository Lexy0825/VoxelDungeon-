# Makefile per il gioco voxel (main.cpp) con raylib statica su MinGW-w64.
#
# Comandi:
#   mingw32-make         compila main.exe
#   mingw32-make run     compila main.exe e lo avvia
#   mingw32-make clean   elimina main.exe

# --- Strumenti e percorsi -----------------------------------------------

# Compilatore C++ (MinGW-w64 su Windows).
CXX := g++

# Cartella principale di raylib (versione 6.2, win64, MinGW-w64).
RAYLIB_DIR := raylib-6.2_win64_mingw-w64

# Header di raylib (raylib.h, raymath.h, rlgl.h).
RAYLIB_INC := $(RAYLIB_DIR)/include

# Libreria statica di raylib.
RAYLIB_LIB := $(RAYLIB_DIR)/lib/libraylib.a

# --- Opzioni ------------------------------------------------------------

# C++17, ottimizzazione di secondo livello, percorsi degli header.
CXXFLAGS := -std=c++17 -O2 -I$(RAYLIB_INC)

# Librerie di sistema richieste da raylib su Windows:
# OpenGL, GDI e multimedia (suono/timer).
LDFLAGS := -lopengl32 -lgdi32 -lwinmm

# --- File del progetto --------------------------------------------------

# Eseguibile prodotto.
TARGET := main.exe

# Sorgente del gioco.
SRC := main.cpp

# Header condiviso con debug_view.cpp (formato dei file debug_*.bin).
HEADERS := debug_shared.h

# --- Regole -------------------------------------------------------------

# Target fittizi: non corrispondono a file reali.
.PHONY: all run clean

# Target predefinito: compila l'eseguibile.
all: $(TARGET)

# Compila e linka main.exe.
# Si rifà se cambiano main.cpp, debug_shared.h o la libreria raylib.
$(TARGET): $(SRC) $(HEADERS) $(RAYLIB_LIB)
	$(CXX) $(CXXFLAGS) $(SRC) $(RAYLIB_LIB) -o $(TARGET) $(LDFLAGS)

# Compila (se serve) e avvia il gioco.
run: $(TARGET)
	./$(TARGET)

# Elimina l'eseguibile compilato.
clean:
	rm -f $(TARGET)
