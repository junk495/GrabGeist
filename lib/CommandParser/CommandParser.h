// CommandParser.h
// Zerlegt Textbefehle (eine Zeile) in einen strukturierten Befehl.
// Reine Logik - hardwareunabhaengig und testbar.

#pragma once

#include <cstdint>
#include <string>

// Geparster Befehl
struct Command {
    enum class Type { NONE, MOVE, PEEK, STOP, STATUS, RAW, AUTO, MAP, RESETLOG, RAMP, SPEED, RANDOM, PROGRANDOM, TRIG, LEVEL, LEVELSTREAM, BUZZ, BATTERY };
    enum class Peek { LEFT_PLUS, LEFT, RIGHT, RIGHT_PLUS, TOP, HIDE };
    enum class StreamCmd { NONE, ON, OFF };

    Type type = Type::NONE;
    float x = 0.0f;            // MOVE: Ziel X [mm]
    float y = 0.0f;            // MOVE: Ziel Y [mm]
    bool  snap = false;        // MOVE: true = Sprung, false = weiche Bewegung
    Peek  peek = Peek::HIDE;   // PEEK: Ziel-Preset
    uint16_t rawL = 1500;      // RAW: linker Servo-Puls [us]
    uint16_t rawR = 1500;      // RAW: rechter Servo-Puls [us]
    float    ramp = -1.0f;     // RAMP: Strombegrenzung [us/s]; -1 = nur abfragen
    float    speed = -1.0f;    // SPEED: 0..100 %; -1 = nur abfragen
    float    trigMv = -1.0f;   // TRIG: Ausloese-Schwelle [mV]; -1 = nur abfragen
    StreamCmd levelStream = StreamCmd::NONE;   // LEVELSTREAM: ON/OFF; NONE = abfragen
    float    buzzFreq = -1.0f;   // BUZZ: Piep-Frequenz [Hz]; -1 = Standard (2700)
};

class CommandParser {
public:
    // Zerlegt eine Zeile (ohne Zeilenumbruch) in einen Befehl.
    // Liefert false, wenn die Zeile nicht verstanden wurde.
    static bool parse(const char* line, Command& out);
};
