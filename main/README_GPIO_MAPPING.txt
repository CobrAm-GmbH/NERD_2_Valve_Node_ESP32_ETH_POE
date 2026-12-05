<<<<<<< HEAD
Mappatura GPIO aggiornata — Valve Node S3
Funzione				ESP32-S3 GPIO		Collegamento
TMC STEP				GPIO35				STEP TMC2209
TMC DIR					GPIO36				DIR TMC2209
TMC EN					GPIO37				EN TMC2209, attivo LOW
TMC DIAG				GPIO38				DIAG / StallGuard
TMC UART RX ESP32		GPIO33				Nodo UART single-wire (RX)
TMC UART TX ESP32		GPIO34				Verso nodo UART tramite 1 kΩ (RX)
W5500 MISO				GPIO12				Ethernet SPI
W5500 MOSI				GPIO11				Ethernet SPI
W5500 SCLK				GPIO13				Ethernet SPI
W5500 CS				GPIO14				Ethernet SPI
W5500 RST				GPIO9				Ethernet reset
W5500 INT				GPIO10				Ethernet interrupt

UART TMC2209 single-wire attuale
GPIO34 TX ESP32 ──[1 kΩ]──┬── PDN_UART / RX TMC2209
                          │
GPIO33 RX ESP32 ──────────┘

Stato attuale dal file: UART TMC su GPIO33/34, STEP/DIR/EN/DIAG su 35/36/37/38, W5500 su 9–14.

=======
Mappatura GPIO aggiornata — Valve Node S3
Funzione				ESP32-S3 GPIO		Collegamento
TMC STEP				GPIO35				STEP TMC2209
TMC DIR					GPIO36				DIR TMC2209
TMC EN					GPIO37				EN TMC2209, attivo LOW
TMC DIAG				GPIO38				DIAG / StallGuard
TMC UART RX ESP32		GPIO33				Nodo UART single-wire (RX)
TMC UART TX ESP32		GPIO34				Verso nodo UART tramite 1 kΩ (RX)
W5500 MISO				GPIO12				Ethernet SPI
W5500 MOSI				GPIO11				Ethernet SPI
W5500 SCLK				GPIO13				Ethernet SPI
W5500 CS				GPIO14				Ethernet SPI
W5500 RST				GPIO9				Ethernet reset
W5500 INT				GPIO10				Ethernet interrupt

UART TMC2209 single-wire attuale
GPIO34 TX ESP32 ──[1 kΩ]──┬── PDN_UART / RX TMC2209
                          │
GPIO33 RX ESP32 ──────────┘

Stato attuale dal file: UART TMC su GPIO33/34, STEP/DIR/EN/DIAG su 35/36/37/38, W5500 su 9–14.

>>>>>>> b3986246ecf1f33f53d0ae14e9a252b761035420
43/44 non usarli per TMC: ESP-IDF li usa come console UART.