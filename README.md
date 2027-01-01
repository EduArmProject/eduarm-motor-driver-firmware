# EduArm — Firmware du driver moteur CAN FD

Firmware **C** du driver moteur pas à pas d'**EduArm**, bras robotique éducatif développé en équipe. Il tourne sur la carte driver conçue sous KiCad : [eduarm-motor-driver-pcb](https://github.com/EduArmProject/eduarm-motor-driver-pcb).

![C](https://img.shields.io/badge/C-00599C?logo=c&logoColor=white&style=for-the-badge)
![STM32](https://img.shields.io/badge/STM32G431-03234B?logo=STMicroelectronics&logoColor=white&style=for-the-badge)
![CAN FD](https://img.shields.io/badge/CAN%20FD-005A9C?style=for-the-badge)

## Matériel piloté

- Microcontrôleur **STM32G431CBT6** (Cortex-M4F, FDCAN)
- Driver pas à pas **TMC2209** : STEP/DIR, configuration par UART, micro-pas jusqu'à 1/256, détection de blocage StallGuard
- Encodeur magnétique **AS5047P 14 bits** en SPI pour le retour de position
- Bus **CAN FD** chaînable, 1 Mbit/s nominal et jusqu'à 5 Mbit/s en phase de données (BRS)
- Adresse du driver lue sur le commutateur DIP de la carte, LED d'état, programmation SWD

## Fonctions

- Contrôle moteur en **boucle fermée** à partir de l'encodeur : homing, rampes d'accélération, PID et limites de sécurité
- **Protocole CAN FD maison** : trames de mouvement, de homing, d'arrêt prioritaire, de rapport de position et d'erreur, avec adressage individuel des drivers et broadcast
- Configuration du TMC2209 par UART (courant, micro-pas, modes silencieux/couple)
- Architecture en couches : application, composants, PID et protocoles dans `EduArmLib/`, code généré et point d'entrée dans `Core/`

## Structure du dépôt

```text
.
├── Core/                 # code STM32CubeMX : main, interruptions, démarrage
├── EduArmLib/
│   ├── Application/      # logique applicative du driver
│   ├── Components/       # pilotes des composants de la carte
│   ├── PID/              # régulation de position
│   └── Protocols/        # protocole CAN FD EduArm
├── DRIVER_STM32.ioc      # configuration STM32CubeMX
└── STM32G431CBTX_FLASH.ld
```

## Compilation et flash

1. Ouvrir le projet dans **STM32CubeIDE** (le fichier `DRIVER_STM32.ioc` décrit la configuration des périphériques).
2. Compiler la configuration Debug ou Release.
3. Flasher la carte par **SWD** avec un ST-Link, en respectant la règle d'alimentation de la carte : ne pas alimenter simultanément par le 24 V et par le ST-Link avec le cavalier d'isolation fermé.

## Projets liés

- Carte driver KiCad : [EduArmProject/eduarm-motor-driver-pcb](https://github.com/EduArmProject/eduarm-motor-driver-pcb)
- Organisation du projet : [EduArmProject](https://github.com/EduArmProject)
