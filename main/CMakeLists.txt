idf_component_register(
    SRCS
        "main.c"
        "can_tracer.c"
        "mcp2518fd.c"
        "can_trace_view.c"
        "can_dbc.c"        # DBC-Parser + Dekodierung (DBC-Datei von der SD-Karte)
        "can_cfg.c"        # Konfiguration von der SD-Karte (TRACER.CFG, C0.CFG, C1.CFG)
        "can_errlog.c"     # Fehlerspeicher (PSRAM, ueberlebt Software-Reset, /api/errors)
        "can_wifi.c"       # WLAN-Station + HTTP (nur lesend) ueber ESP32-C6
        "can_evt.c"        # Event-Trace (Trigger aus [event] des Profils)
        "can_time.c"       # Uhrzeit per NTP vom Router (nur Kommentarzeilen + Dateidatum)
        "can_sdw.c"        # gemeinsamer ausgerichteter SD-Schreibweg + Zeilenformat (REC + EVT)
    INCLUDE_DIRS "."
    EMBED_TXTFILES "web/index.html"   # Weboberflaeche (GET /), nullterminiert eingebettet
    REQUIRES
        esp_wifi
        esp_netif
        lwip
        esp_event
        esp_http_server
        nvs_flash
        fatfs
        esp_driver_twai
        esp_driver_spi
        esp_driver_gpio
        esp_driver_ledc
        esp_timer
        esp_app_format     # Firmware-Kennung (esp_app_get_elf_sha256) fuer /api/ids
        esp_mm             # esp_cache_msync (Fehlerspeicher im PSRAM)
        lvgl__lvgl
        bsp_extra
        espressif__esp_lvgl_port
        waveshare__esp32_p4_wifi6_touch_lcd_7b
)

# ---- Firmware-Varianten: bestimmt NUR durch den Namen des Build-Ordners (10.12.2026) ----
# Vorher per Umgebungsvariable beim Konfigurieren: CMake konfiguriert aber bei jeder Aenderung einer
# CMakeLists.txt selbst neu - ohne die Variable -> build_vt war unbemerkt wieder Normalbetrieb.
# Jetzt kann eine Variante weder verloren gehen noch versehentlich im Ordner "build" landen.
#   idf.py build                  -> Normalbetrieb (Ordner build)
#   idf.py -B build_sdt  build    -> SD-Stresstest (Mustergenerator statt CAN)
#   idf.py -B build_vt   build    -> Verlust-Test (Fehlereinspeisung, main/can_vt.h)
#   idf.py -B build_evt  build    -> EVT-Dauertest (automatische Events, main/can_evt_test.h)
#   idf.py -B build_flood build   -> Flut-Test (Aktiv-Modus zufaellig aus/an, main/can_flood_test.h)
#   idf.py -B build_dual build    -> Zweikanal-Test: der andere Chip liest parallel mit (eigene Queue -> zaehlender
#                                    Abnehmer, /api/ids dual)
#   idf.py -B build_flood_dual build -> Flut-Test + Zweikanal-Test zusammen
#   idf.py -B build_errt build    -> Fehlerspeicher-Test: 60 s nach Einschalten SW-Reset, 60 s spaeter Absturz
#                                    (main/can_errlog.h, /api/ids fw.errt)
#   idf.py -B build_swts build    -> Vergleich mit alten Software-Zeitstempeln
#   idf.py -B build_ohne build    -> ohne ROM-Cache-Patch (components/esp_rom/CMakeLists.txt)
#   idf.py -B build_dbct build    -> DBC-Parser-Abnahme: vergleicht die von SD gelesene DBC aus C0.CFG mit einer
#                                    einkompilierten Referenztabelle (CT_DBC_REF, nicht im Projekt) -> /api/ids dbct
# Kontrolle nach dem Flashen: tools/check_fw.ps1 (ELF-Hash) bzw. /api/ids fw.sdt / fw.vt.
get_filename_component(CT_BUILD_DIR_NAME "${CMAKE_BINARY_DIR}" NAME)
if(CT_BUILD_DIR_NAME STREQUAL "build_sdt")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_SD_STRESS=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_vt")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_VERLUST_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_evt")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_EVT_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_flood")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_FLOOD_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_dual")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_DUAL_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_flood_dual")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_FLOOD_TEST=1 CT_DUAL_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_errt")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_ERR_TEST=1)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_swts")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_HW_TS=0)
elseif(CT_BUILD_DIR_NAME STREQUAL "build_dbct")
    # Referenztabelle (C-Datei mit g_dbc_msgs/g_dbc_msg_count) liegt ausserhalb des Projekts.
    # Pfad per Umgebungsvariable CT_DBC_REF, sonst ../CAN-Tracer_lokal/main/dbc_ref.c
    if(DEFINED ENV{CT_DBC_REF})
        set(CT_DBC_REF "$ENV{CT_DBC_REF}")
    else()
        get_filename_component(CT_DBC_REF "${CMAKE_SOURCE_DIR}/../CAN-Tracer_lokal/main/dbc_ref.c" ABSOLUTE)
    endif()
    if(NOT EXISTS "${CT_DBC_REF}")
        message(FATAL_ERROR "build_dbct: Referenztabelle nicht gefunden: ${CT_DBC_REF}")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CT_DBC_TEST=1)
    target_sources(${COMPONENT_LIB} PRIVATE "${CT_DBC_REF}")
endif()
message(STATUS "CAN-Tracer Firmware-Variante: ${CT_BUILD_DIR_NAME}")
