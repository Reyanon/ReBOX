<p align="center">
  <img src="vita/sce_sys/pic0.png" width="840" alt="ReBOX">
</p>

<h1 align="center">ReBOX</h1>

<p align="center">
  <b>Arcade board emulator for PlayStation Vita</b><br>
  MAME drivers ported to C &middot; version 1.4.0 &middot; <!--n:sets-->8493<!--/n--> sets, <!--n:drivers-->601<!--/n--> MAME drivers
</p>

<div align="center">
  
  <a href="https://ko-fi.com/reyanon"><img src="https://ko-fi.com/img/githubbutton_sm.svg" alt="Support me on Ko-fi"></a>
</div>

Quick Link: <a href="https://reyanon.github.io/ReBOX/editor/">Theme editor</a> · <a href="https://github.com/Reyanon/ReBOX/releases/tag/romcopy-v1.2.4">ROM copy tool</a>
  
---

## Table of Contents

1. [Introduction](#1-introduction)
2. [Highlights](#2-highlights)
3. [Supported Boards](#3-supported-boards)
4. [Download](#4-download)
5. [Installation](#5-installation)
6. [Usage](#6-usage)
7. [ROM Copy Tool (rebox-romcopy)](#7-rom-copy-tool-rebox-romcopy)
8. [Building from Source](#8-building-from-source)
9. [Project Layout](#9-project-layout)
10. [Accuracy and Testing](#10-accuracy-and-testing)
11. [License and Credits](#11-license-and-credits)
12. [Support](#12-support)

---

## 1. Introduction

ReBOX is an arcade board emulator for the PS Vita. It covers boards from Capcom, Taito, Data East, Konami, Sega, SNK,
Namco, Sony, Irem, IGS, Seibu, Cave, Midway, Atari, Toaplan, Kaneko, Incredible Technologies and many more.

Each board is a C port of its [MAME](https://www.mamedev.org/) driver: memory map, machine configuration, video
chips and sound chips follow MAME. The MAME device framework is not used; the drivers are written directly against a
small shared core, so that they run on a PS Vita at full speed. The PlayStation-based boards (Sony ZN-1 / ZN-2 and
Namco System 10 / 11 / 12) run on a PS1 core built from [PCSX-ReARMed](https://github.com/notaz/pcsx_rearmed), and
Sega ST-V on a Saturn core built from [Yabause](https://github.com/Yabause/yabause) and YabaSanshiro.

Version 1.0.0 is the first full release.

The target for every game is a locked 60 fps on a PS Vita at 444 MHz without frame skipping, sound without dropouts,
and no errors that affect play. Every frame is emulated and drawn.

## 2. Highlights

**Core**
- Board drivers ported from MAME 0.289, from 8-bit classics and vector games up to CPS3, Neo Geo, Sega System 32,
  Y-Board and Model 2A, Cave CV1000, PGM, PGM2, Seibu SPI, Kaneko Super Nova, Incredible Technologies 32-bit, the Hyperstone E1
  boards, the Williams 6809 boards, Bally Midway MCR and the Midway T / Wolf / Y units (see
  [Supported Boards](#3-supported-boards)).
- PlayStation-based boards: Sony ZN-1 / ZN-2 (Capcom, Raizing, Tecmo, Taito, ...) and Namco System 10 / 11 / 12 (Tekken 3,
  Tekken Tag Tournament, Soul Calibur, ...), on a PS1 core built from PCSX-ReARMed with its dynamic recompiler; the
  boards' own parts (sound boards, protection, flash) follow MAME.
- CPUs:
  - Musashi (68000, 68EC020) and superzazu/z80.
  - Ports of MAME's cores: SH-2 and SH-3 (with a dynamic recompiler to ARM), V60 / V70, TMS34010, i386, i8086 / 80186,
    ARM7, NEC V20-V35, HuC6280, HD6309, 6502, 6800, 6805, 6809, Konami, 8080, MCS-48 / 51, M37710, M740, TLCS-90,
    TLCS-900, ADSP-2100, TMS320C1x, TMS57002, uPD7725, PIC16C5x, uPD7810, S2650, T11, H8, MB88xx, HMCS40, the
    Cinematronics CCPU and Hyperstone E1.
- Sound: ymfm for the Yamaha FM chips and ports of MAME's PCM and PSG chips (QSound, YMZ770, YMF271, YMZ280B, ICS2115,
  C140, C352, MultiPCM, K054539, ES5505 / ES5506, QS1000, OKI MSM6295, AY-3-8910, POKEY, TMS5220, Votrax, ...).
- Game lists, ROM layouts and input ports (with DIP switches) are generated from the MAME sources.
- Drawing and the heavier sound chips run on other CPU cores, so emulation, drawing and sound of a frame overlap.

**Frontend**
- Game list with a tab for each maker, grouped by board, genre, rating, publisher or year, and a Playable / All /
  Favorites filter. Each game's rating as stars (bestgames.ini, or your own from ROM Copy or the Info: tap a star or press L / R), sortable best first. Snaps and marquees from your own folders.
- Save states (10 slots plus quick save / load), DIP switches, test mode, cheats where the driver has them.
- Button mapping with turbo and combo keys, two players, external controllers. Bluetooth pads the Vita does not
  accept by itself work through the bundled [RePad](https://github.com/Reyanon/RePad) plugin.
- Touch buttons and touch in the game list and the menus.
- Rear touch pad areas as keys (four quarters with L2 / R2 / L3 / R3 at first; move, resize and remap them): for grips with rear buttons.
- Display options:
  - screen size, rotation, filter;
  - scanlines (CRT soft / sharp, every 2 / 3 / 4 px);
  - border (black, graphic, color or marquee);
  - frame rate counter.
- Per-game settings, menu themes, and in-app updates from GitHub.
- Medal games (Taito O System) with an on-screen cabinet panel (lamps, hopper, medal counters).

## 3. Supported Boards

ReBOX runs **<!--n:sets-->8493<!--/n--> sets**, parents and clones (<!--n:parents-->2451<!--/n--> parents), from
the drivers of <!--n:drivers-->601<!--/n--> MAME source files: about <!--n:pct-->41<!--/n-->% of
the <!--n:working-->20554<!--/n--> arcade sets that work in MAME 0.289.

Click a maker to open its boards. The columns:
- *Sets*: the number of sets ReBOX runs on that board.
- *Ported*: the share of the sets that MAME 0.289 runs on the same drivers.

A board below 100% has sets that are not done yet: for example another cabinet, a device that is not emulated, or
ROMs that do not match. CPS3 runs the "no CD" sets only, so the CD sets count as not ported. The game list in the app
shows every set with its board, year, publisher and genre. It also shows the sets and the other working MAME boards
that are not ported yet, greyed out.

<!-- boards:start -->
<details><summary><b>Capcom</b> — 760 sets, 26 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| CPS2 | 325 | 99% |
| CPS1 (with the bootleg boards) | 253 | 94% |
| Mitchell | 24 | 67% |
| CPS3 | 24 | 39% |
| Legendary Wings | 16 | 72% |
| Ghosts'n Goblins | 14 | 93% |
| Side Arms | 13 | 100% |
| Capcom 1943 | 10 | 100% |
| Commando | 10 | 100% |
| Last Duel | 10 | 100% |
| Classic boards (13: Tiger Road, Gun.Smoke, Street Fighter, Bionic Commando, ...) | 61 | 89% |

</details>

<details><summary><b>Taito</b> — 827 sets, 74 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Space Invaders (8080) | 134 | 99% |
| F3 System | 98 | 100% |
| F2 System | 68 | 97% |
| B System | 38 | 100% |
| Z System | 37 | 100% |
| TNZS | 33 | 100% |
| L System | 33 | 91% |
| Asuka & Asuka | 31 | 100% |
| Arkanoid | 29 | 100% |
| SJ System | 28 | 100% |
| Round-Up / The Pit | 27 | 100% |
| Bubble Bobble | 25 | 100% |
| Qix | 17 | 89% |
| Samurai Nihon-Ichi | 15 | 100% |
| Super Qix | 11 | 100% |
| Rastan | 10 | 100% |
| X System | 10 | 100% |
| H System | 9 | 100% |
| O System | 2 | 100% |
| Single-game boards (26: KiKi KaiKai, Operation Wolf, World Grand Prix, Operation Thunderbolt, ...) | 103 | 100% |
| Classic boards (29: The Legend of Kage, Return of the Invaders, The FairyLand Story, Forty-Love, ...) | 69 | 100% |

</details>

<details><summary><b>Data East</b> — 437 sets, 50 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| DECO 16 (DECO Tumble Pop bootlegs, Caveman Ninja, Rohga, Diet Go Go, ...) | 114 | 98% |
| DECO Cassette System | 60 | 100% |
| DECO dec0 | 35 | 100% |
| DECO dec8 | 32 | 100% |
| DECO 32 (Fighter's History, Captain America, Dragon Gun) | 26 | 100% |
| DECO Burger Time | 24 | 100% |
| DECO Astro Fighter | 21 | 100% |
| DECO 156 (DECO Simple 156, Heavy Smash, Backfire) | 19 | 100% |
| DECO MLC | 12 | 80% |
| DECO Liberation | 11 | 100% |
| DECO Karate Champ | 10 | 100% |
| 8-bit boards (11: DECO Express Raider, DECO Pocket Gal, DECO Break Thru, DECO Fire Trap, ...) | 38 | 100% |
| 16-bit boards (5: DECO Karnov, DECO Act-Fancer, DECO Battle Rangers, DECO Mad Motor, ...) | 20 | 90% |
| Classic boards (4: DECO King of Boxer, DECO B-Wings, DECO Mad Alien, DECO Pro Golf) | 15 | 100% |

</details>

<details><summary><b>Konami</b> — 451 sets, 75 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| TMNT 2 | 41 | 100% |
| Mystic Warriors | 30 | 96% |
| Medal (68000, Quick Pick 5, Mogura Desse, Target Panic, ...) | 27 | 95% |
| Nemesis | 23 | 100% |
| GX | 22 | 33% |
| TMNT | 17 | 94% |
| Twin 16 | 14 | 100% |
| Vendetta | 13 | 100% |
| X-Men | 13 | 100% |
| Contra | 10 | 100% |
| Super Contra | 10 | 100% |
| Wild West C.O.W.-Boys of Moo Mesa | 10 | 100% |
| 8-bit boards (26: Lethal Enforcers, The Main Event, The Simpsons, Aliens, ...) | 105 | 99% |
| Classic boards (22: Circus Charlie, Hyper Sports, Mega Zone, Time Pilot, ...) | 75 | 83% |
| 16-bit boards (10: G.I. Joe, WEC Le Mans 24, Asterix, Gradius III, ...) | 41 | 82% |

</details>

<details><summary><b>Sega</b> — 887 sets, 29 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| System 16 (System 16B, System 18, System 16A, Gremlin Blockade) | 215 | 88% |
| ST-V | 103 | 96% |
| System 1 | 91 | 98% |
| Mega Drive (Mega-Tech, Bootleg, Mega Play) | 81 | 100% |
| VIC Dual | 60 | 100% |
| System 32 | 54 | 87% |
| System C2 | 51 | 100% |
| Out Run (Hang-On) | 45 | 100% |
| X-Board | 39 | 92% |
| G80 (Raster, Vector) | 28 | 100% |
| System 24 | 25 | 71% |
| Model 2 | 23 | 42% |
| Y-Board | 20 | 95% |
| Z80-3D | 12 | 100% |
| Zaxxon | 12 | 100% |
| System E | 10 | 100% |
| Other boards (6: Deniam 16, Dottori Kun, Sanritsu Appoooh, Sanritsu Bank Panic, ...) | 18 | 100% |

</details>

<details><summary><b>SNK</b> — 452 sets, 17 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Neo Geo (JAMMA PCB) | 279 | 97% |
| Triple Z80 | 55 | 100% |
| SNK 6502 (Lasso) | 31 | 100% |
| Alpha Denshi (Champion Base Ball, Equites, Splendor Blast) | 26 | 100% |
| Alpha 68K | 18 | 100% |
| SNK 68000 | 16 | 94% |
| Beast Busters (Mechanized Attack) | 9 | 100% |
| Alpha 68K N | 5 | 100% |
| Prehistoric Isle | 5 | 100% |
| Alpha 68K I | 4 | 100% |
| Z80 (Main Event, Munch Mobile) | 4 | 100% |

</details>

<details><summary><b>Seibu</b> — 197 sets, 23 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| COP (Raiden II, Legionnaire, Raiden II V33, Cup Soccer Bootleg) | 66 | 100% |
| SPI | 57 | 95% |
| Wiz | 10 | 100% |
| 16-bit boards (10: Raiden, Cabal, Dynamite Duke, Blood Bros, ...) | 44 | 81% |
| 8-bit boards (7: Street Fight, Air Raid, Knuckle Joe, Mustache Boy, ...) | 20 | 94% |

</details>

<details><summary><b>Namco</b> — 939 sets, 22 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Galaxian | 390 | 97% |
| Pac-Man (Sega Pengo) | 160 | 98% |
| Namco 8-bit (Galaga, Rally-X, Mappy, Warp & Warp, ...) | 118 | 92% |
| System 2 | 61 | 100% |
| System 12 | 57 | 98% |
| System 1 | 40 | 100% |
| System 11 | 36 | 100% |
| NA-1/NA-2 | 26 | 100% |
| NB-1/NB-2 | 21 | 100% |
| System 10 | 19 | 100% |
| System 86 | 11 | 100% |

</details>

<details><summary><b>Sony</b> — 101 sets, 1 board</summary>

| Board | Sets | Ported |
|---|---:|---:|
| ZN-1/ZN-2 | 101 | 97% |

</details>

<details><summary><b>Irem</b> — 195 sets, 16 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| M72 | 45 | 91% |
| M92 | 40 | 97% |
| M62 | 26 | 100% |
| M90 | 19 | 100% |
| Vigilante | 14 | 93% |
| M107 | 6 | 100% |
| M58 | 6 | 100% |
| M52 | 4 | 100% |
| M63 | 4 | 100% |
| M57 | 2 | 100% |
| Classic boards (6: M10, Traverse USA, M80, Red Alert, ...) | 29 | 96% |

</details>

<details><summary><b>IGS</b> — 175 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| PGM | 150 | 100% |
| PGM2 | 21 | 100% |
| Lord of Gun | 4 | 100% |

</details>

<details><summary><b>Midway</b> — 265 sets, 9 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Williams 6809 | 60 | 100% |
| MCR (MCR-68k, MCR-3) | 56 | 98% |
| Y-Unit | 43 | 72% |
| Bally/Sente SAC-1 | 39 | 97% |
| T-Unit | 29 | 100% |
| Wolf Unit | 25 | 100% |
| Astrocade | 13 | 100% |

</details>

<details><summary><b>Atari</b> — 297 sets, 36 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| System 2 | 34 | 100% |
| Gauntlet | 28 | 100% |
| System 1 | 27 | 100% |
| Asteroids | 21 | 100% |
| G1 | 13 | 100% |
| GX2 | 12 | 100% |
| Black Widow | 10 | 100% |
| Centipede | 9 | 52% |
| Missile Command | 9 | 80% |
| Cloak & Dagger | 8 | 100% |
| Crystal Castles | 8 | 100% |
| Football | 8 | 100% |
| Tetris | 8 | 66% |
| Vindicators | 8 | 100% |
| Sprint 2 | 7 | 100% |
| Battlezone | 6 | 100% |
| Klax | 6 | 75% |
| Major Havoc | 6 | 100% |
| Tempest | 6 | 100% |
| Toobin' | 6 | 100% |
| Blasteroids | 5 | 100% |
| Escape | 5 | 100% |
| G42 | 5 | 100% |
| Skull & Crossbones | 5 | 100% |
| Star Wars | 5 | 100% |
| Xybots | 5 | 100% |
| Cyberball | 4 | 40% |
| Food Fight | 4 | 100% |
| Rampart | 4 | 100% |
| Avalanche | 3 | 100% |
| Relief Pitcher | 3 | 100% |
| Arcade Classics | 2 | 100% |
| Off the Wall | 2 | 100% |
| Shuuz | 2 | 100% |
| ThunderJaws | 2 | 100% |
| Batman | 1 | 100% |

</details>

<details><summary><b>Technos</b> — 94 sets, 17 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Double Dragon | 23 | 100% |
| Double Dragon 3 | 16 | 100% |
| WWF Superstars | 8 | 100% |
| Block Out | 6 | 100% |
| Xain'd Sleena | 6 | 100% |
| Mat Mania | 4 | 100% |
| Renegade | 4 | 100% |
| U.S. Championship V'ball | 4 | 100% |
| Battle Lane | 3 | 100% |
| China Gate | 3 | 75% |
| Dog Fight | 3 | 100% |
| Mysterious Stones | 3 | 100% |
| Shadow Force | 3 | 100% |
| Super Dodge Ball | 3 | 100% |
| Tag Team Wrestling | 3 | 100% |
| Bogey Manor | 1 | 100% |
| Syusse Oozumou | 1 | 100% |

</details>

<details><summary><b>Cave</b> — 97 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Cave 68000 | 63 | 88% |
| CV1000 | 28 | 100% |
| Face LINDA | 6 | 100% |

</details>

<details><summary><b>Toaplan</b> — 183 sets, 6 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| GP9001 | 75 | 85% |
| Snow Bros | 39 | 100% |
| Toaplan 1 | 31 | 96% |
| Slap Fight | 18 | 94% |
| Twin Cobra | 15 | 100% |
| Wardner | 5 | 100% |

</details>

<details><summary><b>Seta</b> — 129 sets, 4 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Seta Hardware (DownTown) | 78 | 100% |
| Seta 2 | 27 | 96% |
| SSV | 24 | 72% |

</details>

<details><summary><b>Jaleco</b> — 134 sets, 21 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Mega System 1 | 54 | 98% |
| Mega System 32 | 13 | 65% |
| Tetris Plus 2 | 9 | 81% |
| Classic boards (18: Driving Games, Scud Hammer, Exerion, Blue Print, ...) | 58 | 100% |

</details>

<details><summary><b>Psikyo</b> — 33 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Psikyo 68EC020 | 17 | 94% |
| PS3/PS5 | 13 | 92% |
| PS4 | 3 | 37% |

</details>

<details><summary><b>Kaneko</b> — 135 sets, 9 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Kaneko16 (Kaneko 16, EXPRO-02, Gals Panic, Jackie Chan, ...) | 82 | 100% |
| Super Nova System | 40 | 100% |
| Air Buster (DJ Boy, Heavy Unit) | 13 | 100% |

</details>

<details><summary><b>NMK</b> — 84 sets, 2 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| NMK16 | 84 | 81% |

</details>

<details><summary><b>Video System</b> — 67 sets, 12 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Power Spikes | 31 | 100% |
| Aero Fighters | 1 | 100% |
| Other boards (10: Pipe Dream, Rabbit Punch, F-1 Grand Prix, Tail to Nose, ...) | 35 | 97% |

</details>

<details><summary><b>Tecmo</b> — 92 sets, 14 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| World Cup (Tehkan World Cup, '90, '90 bootleg) | 21 | 100% |
| Rygar | 15 | 100% |
| Ninja Gaiden | 14 | 100% |
| Tehkan Senjyo | 8 | 100% |
| Tecmo 16 | 7 | 100% |
| Bomb Jack | 6 | 100% |
| Tehkan Pinball Action | 6 | 100% |
| Tecmo System | 5 | 100% |
| Super Pinball Action (Comad Gals Pinball) | 4 | 80% |
| Tecmo Bowl | 4 | 100% |
| Solomon's Key | 2 | 100% |

</details>

<details><summary><b>Metro</b> — 43 sets, 1 board</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Metro | 43 | 89% |

</details>

<details><summary><b>Eolith</b> — 24 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Gradation 2D, 16-bit | 24 | 92% |

</details>

<details><summary><b>Gaelco</b> — 117 sets, 4 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Gaelco (CG-1V/GAE1, World Rally, Splash) | 117 | 100% |

</details>

<details><summary><b>Nintendo</b> — 201 sets, 7 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| PlayChoice-10 | 56 | 100% |
| VS. System | 56 | 100% |
| Donkey Kong | 48 | 100% |
| Nintendo 8080 | 12 | 100% |
| Popeye | 10 | 100% |
| Space Firebird | 10 | 100% |
| Punch-Out!! | 9 | 100% |

</details>

<details><summary><b>Nichibutsu</b> — 104 sets, 9 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Nichibutsu (Crazy Climber, Armed F, Seicross, Cop 01, ...) | 79 | 98% |
| Galivan | 14 | 100% |
| Terra Cresta | 11 | 100% |

</details>

<details><summary><b>Orca</b> — 45 sets, 5 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Orca (Kyugo, Marine Boy, OVG-40c, Espial, ...) | 45 | 93% |

</details>

<details><summary><b>Yun Sung</b> — 40 sets, 4 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Yun Sung (Paradise, NMG5, 16, 8-bit) | 40 | 100% |

</details>

<details><summary><b>Exidy</b> — 57 sets, 4 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Exidy (6502, 440, Universal Game Board, Star Fire) | 57 | 100% |

</details>

<details><summary><b>Dooyong</b> — 33 sets, 2 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Dooyong | 25 | 100% |
| Gun Dealer | 8 | 100% |

</details>

<details><summary><b>ESD</b> — 21 sets, 1 board</summary>

| Board | Sets | Ported |
|---|---:|---:|
| ESD 16-bit | 21 | 100% |

</details>

<details><summary><b>SunA</b> — 30 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| SunA 8 Bit (Goindol) | 25 | 100% |
| SunA 16 Bit | 5 | 100% |

</details>

<details><summary><b>Cinematronics</b> — 82 sets, 3 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Cinematronics (Vector, Jack, Leland) | 82 | 100% |

</details>

<details><summary><b>Universal</b> — 58 sets, 5 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Universal (Cosmic Alien, Mr. Do's Castle, Zero Hour) | 42 | 100% |
| Mr. Do! | 9 | 100% |
| Lady Bug | 7 | 100% |

</details>

<details><summary><b>UPL</b> — 26 sets, 2 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| UPL (Ninja-Kid II, Nova 2001) | 26 | 100% |

</details>

<details><summary><b>Playmark</b> — 14 sets, 1 board</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Playmark | 14 | 100% |

</details>

<details><summary><b>Fuuki</b> — 9 sets, 2 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Fuuki (FG-3, FG-2) | 9 | 100% |

</details>

<details><summary><b>Other makers</b> — 558 sets, 52 boards</summary>

| Board | Sets | Ported |
|---|---:|---:|
| Incredible Technologies (32-bit, 8-bit) | 119 | 99% |
| Amstar Phoenix | 50 | 100% |
| Sun Electronics (Route 16, Shanghai III, Kangaroo, Markham, ...) | 41 | 95% |
| Hyperstone E1 (SemiCom, F2 System, Limenko Power System 2, ...) | 39 | 100% |
| Dynax / Nakanihon | 29 | 47% |
| Century CVS | 23 | 100% |
| Gottlieb System 80 | 22 | 78% |
| Nihon System Free Kick | 20 | 100% |
| Valadon Bagman | 18 | 100% |
| Jaleco Naughty Boy | 14 | 100% |
| The Game Room Lethal Justice | 13 | 100% |
| Epos Tristar | 12 | 100% |
| EFO Cedar Magnet System | 10 | 100% |
| SemiCom 68020 | 7 | 100% |
| Unico | 5 | 100% |
| Other boards (28: Centuri Killer Comet, Electronic Devices Fantasy Land, Konami Kamikaze / Astro Invader, Min Corp. Gumbo, ...) | 136 | 100% |

</details>

<!-- boards:end -->

### Speed

The heaviest game of each board was measured on a PS Vita at 444 MHz in play (coin, start, buttons pressed):
- 108 of the first 125 games measured hold 60 fps.
- 11 more drop below 60 fps only in a few heavy moments.
- Not every board ported after that measurement has been measured yet. Sony ZN-1 / ZN-2 games hold 60 fps, also
  right after loading a save state.

Known slower games:

| Set | FPS | Notes |
|---|---|---|
| `tdragon2` (Thunder Dragon 2) | about 40 | NMK16: the drawing is too heavy for now |
| `tattass` (Tattoo Assassins) | about 45 | the BSMT2000 sound DSP is too heavy |
| `luckywld` (Lucky & Wild) | about 57 | drawing |
| `wpksoc`, `kftgoal` (Irem M107 football) | about 57 | during the match |
| `mk` (Mortal Kombat) | about 57 | the sound board |
| `thunderj` (ThunderJaws) | about 44 | the two 68000s |
| `batman` (Batman) | about 57 | the two 68000s |
| `ibara`, `espgal2`, `ddpdfk` (Cave CV1000) | 55-60 | slowdown in the heaviest bullet patterns |

**Fourth CPU core.** The speed was measured with the Vita's fourth CPU core open to the app.
- ReBOX opens it by itself when the system code matches the one verified on firmware 3.65.
- With the core closed, the heaviest games run slower.

The app sets 444 MHz by itself, so an overclock plugin is not needed.

### Getting full speed

The speeds above are those of a Vita set up as below. When a game runs far slower than that (for example a Cave
CV1000 game at 10 fps instead of 60), the cause is almost always the Vita's setup, not the game. Check these in order:

1. **See the speed.** Options > Display > Show FPS puts the frame rate on the game screen. 60 is full speed.
2. **Clock plugins.** ReBOX raises the CPU to 444 MHz (and the GPU and bus clocks) by itself when it starts. A clock
   plugin (PSVshell, oclockvita ...) with a profile for ReBOX (title ID `RBOX00001`) sets its own clocks over that,
   and a lower profile slows every game.
   - Delete the plugin's profile for ReBOX, or set it to 444 MHz.
   - Or take the plugin out of `ur0:tai/config.txt` (put `#` before its line) and reboot.
3. **Unsafe homebrew.** ReBOX is installed as unsafe homebrew: its CPU recompilers (the SH-3 of Cave CV1000, the ARM
   CPUs of IGS PGM2 and other boards, the ADSP-2100 of Midway sound boards) need memory they can run code from.
   - Keep *Enable Unsafe Homebrew* on in Settings > HENkaku Settings.
   - Without it those CPUs fall back to their interpreters, which are several times slower.
4. **The fourth CPU core.** ReBOX opens the Vita's fourth CPU core to its threads by itself (the method of
   CoreUnlocker80000H) when the system code matches the one verified on firmware 3.65.
   - On other firmware the core stays closed, and the heaviest games (CV1000 among them) lose some speed.
   - CoreUnlocker80000H installed as a plugin does no harm: ReBOX then finds the core already open.
5. **Plugins that run in every app.** Plugins under `*ALL` in `ur0:tai/config.txt` (overlays, screen recorders,
   network tools ...) take CPU time from every game.
   - If a game is slow, put `#` before those lines, reboot and try again.
6. **Frame skip.** Options > Display > Frame skip is Off by default, and the speeds above are measured with it Off.
   - Auto skips drawing a frame only when a game falls behind. The game and its sound keep their speed, and the
     picture moves less smoothly.
   - 1 and 2 draw only every second or third frame.
7. **The latest version.** Speed improves from release to release. Use the latest
   [release](https://github.com/Reyanon/ReBOX/releases/latest).

If a game is still slow after all of these, open an [issue](https://github.com/Reyanon/ReBOX/issues) with the set name,
the FPS shown, your firmware and the plugins in `ur0:tai/config.txt`.

### Known issues

- Irem 8-bit boards (M52, M58, M62, M63): sound is the plain mix of the AY and MSM chips, without the board's filter
  and drum circuits.
- Seibu SPI cartridge sets write their sound flash on the first start. That first start takes several minutes; later
  starts are immediate.
- Some sets list ROM files that are not in the MAME 0.260 romsets, for example `cameltry`, `wgp2`, `dietgo`,
  `brkthru` and `progear`. They stay in the list and start when the zip has the files that MAME 0.289 expects.

## 4. Download

Prebuilt binaries are published on the [Releases](../../releases) page. The current version is **1.4.0**; 1.0.0 was the first
full release; the next releases are 1.5.0, 1.6.0, ..., with fixes between them numbered 1.4.1, 1.4.2, ...

| File | Platform | Contents |
|---|---|---|
| `ReBOX_vX.Y.Z_vita.zip` | PS Vita / PS TV | `ReBOX_vX.Y.Z_vita.vpk`, the game lists in `data/rebox/gamelist/` and an empty `data/rebox/roms/` folder |
| `rebox_romlist.json`, `rebox.dat` | any | the supported ROM sets of that release (JSON, and a Logiqx DAT for ROM managers) |
| `rebox-romcopy-vX.Y.Z-<system>` | Windows, macOS, Linux | the ROM copy tool (its own `romcopy-v*` release) |

**ROM copy tool.** `rebox-romcopy` copies the sets ReBOX runs from your MAME ROM folders (non-merged, split or merged)
to the Vita's `data/rebox/roms` folder, clrmamepro style: it reads the latest release's ROM list, scans the card, and
copies the sets that are missing or rebuilds them from the files it finds. Tick sets or double-click one to copy only
those. See [ROM Copy Tool](#7-rom-copy-tool-rebox-romcopy).

The releases contain the emulator only. **No ROMs or game artwork are included or provided.**
You must supply ROM images of games you own.

## 5. Installation

### PS Vita

Requirements:
- A PS Vita or PS TV that can install homebrew VPK files with [VitaShell](https://github.com/TheOfficialFloW/VitaShell).
- No extra plugin or system file is needed.

**Install the VPK**

1. Extract `ReBOX_vX.Y.Z_vita.zip` on your PC.
2. Start VitaShell on the Vita and connect it to the PC:
   - USB: press **SELECT** in VitaShell, connect the cable, and the memory card appears as a drive; or
   - FTP: press **SELECT** in VitaShell and connect an FTP client to the address shown on screen.
3. Copy `ReBOX_vX.Y.Z_vita.vpk` to `ux0:` (any folder, for example `ux0:downloads/`).
4. Disconnect, open the folder in VitaShell, select the `.vpk` and press **X** to install.
   Accept the extended permissions prompt. A **ReBOX** bubble appears on the home screen (title ID `RBOX00001`).
5. The `.vpk` file can be deleted after installation.

**Add ROMs**

1. The game lists are also inside the VPK. At start, ReBOX copies any list missing from `ux0:data/rebox/gamelist/`
   there. Lists already in that folder are never overwritten, so your own edits stay. Copying the zip's `data`
   folder to `ux0:` is optional.
2. Put your ROM zips in `ux0:data/rebox/roms/`, unchanged and not extracted, for example
   `ux0:data/rebox/roms/pbobble.zip`.
3. Start ReBOX. The *Playable* filter shows the sets whose zip was found.

Updates installed from inside the app also refresh the game lists.

### ROM sets

**Which MAME version.** Use **non-merged romsets from MAME 0.260**: ReBOX is tested with that romset version.
- The drivers and the set list come from the MAME 0.289 source.
- The ROM files of almost every set are the same in 0.260 and 0.289, so 0.289 non-merged romsets work too.
- A few sets changed after 0.260 (see Known issues).
- Romsets older than 0.260 are not tested.

**Non-merged or split.** Non-merged sets are recommended, because each zip has everything. Split sets also work when
the parent zip is in the same folder, because a clone set reads its missing files from the parent zip.

**Zip names.** Keep each set as one zip named after the set, for example `pbobble.zip`. Do not rename or extract the
zips. Files inside a zip are matched by CRC32, so their names do not matter.

**BIOS zips.** Non-merged sets already contain the BIOS files, so no separate BIOS zip is needed. With split sets,
put the BIOS zip in the same folder as the games, as in MAME: `neogeo.zip` (Neo Geo), `stvbios.zip` (Sega ST-V),
`pgm.zip` (IGS PGM), `konamigx.zip` (Konami GX), `decocass.zip` (DECO Cassette).

**Neo Geo BIOS.** Settings > BIOS > Neo Geo picks the BIOS a Neo Geo game starts with: the Europe, US, Asia and Japan
MVS BIOSes or the Universe BIOS 1.0 to 4.0 (MAME's list). It is used from the next game start. The BIOS file comes
from the game's zip (non-merged sets have them all) or `neogeo.zip`; when it is missing, the default Europe MVS BIOS
is used.

**CPS3 and CHD.** CPS3 uses the "no CD" sets, for example `sfiii3n`, `jojoban` and `redearthn`. CHD images are not
used.

### Optional files

| What | Path |
|---|---|
| Game lists (tabs, titles, boards, genres, paths; editable JSON) | `ux0:data/rebox/gamelist/*.json` and `gamelist/<folder>/*.json` |
| Ratings (a line `set half-stars`, 1 to 10; ROM Copy writes it) | `ux0:data/rebox/ratings.txt` |
| Your ratings set in the Info (over ratings.txt; ROM Copy takes them over at its next copy) | `ux0:data/rebox/my_ratings.txt` |
| Border artwork | `ux0:data/rebox/artwork/<set>.png` (or `.jpg`) |
| MAME artwork (bezels) | `ux0:data/rebox/artwork/<set>/default.lay` and its pictures (see [Bezels](#bezels-mame-artwork)) |
| Snaps shown in the game list | `ux0:data/rebox/snap/<set>.png` (or `.jpg`) |
| Videos shown in the game list | `ux0:data/rebox/video/<set>.mp4` |
| Marquees (*Marquee* border) | `ux0:data/rebox/marquee/<set>.png` (or `.jpg`) |
| Box art (layout themes) | `ux0:data/rebox/boxart/<set>.png` (or `.jpg`) |
| UI themes | `ux0:data/rebox/themes/<name>/` (`<name>.json`, `manifest.json`, pictures, music) or `<name>.zip` (see [UI themes](#ui-themes)) |
| MAME cheats | `ux0:data/rebox/cheats/cheat.zip`, or `ux0:data/rebox/cheats/<set>.xml` (see [Cheats](#cheats)) |

**Other folders.** Settings > Folders has a list each for ROM folders (for example RetroArch's), snap folders,
marquee folders, box art folders and artwork folders: add as many as you like, change or remove them (Square). They are searched in their order, ROM folders
after `roms/`. Pictures there are found by set name (`<set>.png` / `.jpg`) or by RetroArch's thumbnail names (the
game's title). The game lists' paths do not need to change.

**Bezels (MAME artwork).** With *Border* set to *Graphic*, a game with MAME artwork is shown in its bezel: a folder
`<set>/` holding `default.lay` and the pictures it names, for example the MAME pack of The Bezel Project (`Bezel.png`
with the hole for the screen). The layout places the game screen; the game is scaled to fit it, and the bezel is
drawn over it. The folder is looked for by set name, then by the parent set's name, in the artwork folders of
Settings > Folders and then in `ux0:data/rebox/artwork/`. A folder with the picture but an empty or missing
`default.lay` shows the picture over the whole screen and the game in the middle. Bezels are not shown with
*Screen* Full screen, when the Vita is turned upright (*Rotate* Vertical L / R), or when a vertical game lies on its side
(*Rotate* Off). The pictures are scaled down on the Vita when the game starts (1920 x 1080 is fine).
Scanlines are made for the bezel's screen size. *Scanlines* > *Grid* draws thin lines between the game's lines and
columns, as on a CRT (best at 2x or more; *CRT soft* also follows the game's lines).

**Game list entries.** Each game in a list names its files:

```json
{"rompath":"/roms/shuuz.zip","title":"Shuuz (version 8.0)","board":"Standalone","publisher":"Atari Games",
 "year":"1990","genre":"Puzzle","marquee":"/marquee/shuuz.png","snap":"/snap/shuuz.png",
 "video":"/video/shuuz.mp4","description":null}
```

- The paths:
  - A path that starts with `/` is in `ux0:data/rebox/`.
  - A full path such as `ux0:roms/shuuz.zip` is used as it is.
  - The ROM file's name (without `.zip`) is the MAME set name.
  - ROMs in another folder are found there too.
- The list files:
  - Every `.json` in `gamelist/` and in its folders is read.
  - Lists with the same tab name are merged.
  - ReBOX adds the lists it ships when they are missing and never overwrites a list already there.

### UI themes

The game list's look can be changed with a UI theme: **Settings > Theme** in the list's options. ReBOX comes with its
own look as the theme **ReBOX** (kept as `ux0:data/rebox/themes/rebox.zip`, made again when it is missing).

A theme can change the whole list screen: the header, the maker tabs, the boards column, the rows and the cursor bar,
the footer's buttons, every word on the screen, the colours, the neon background or a gradient, the snap, box art and
marquee as objects of their own, pictures, a font, music, the cursor sound, the buttons' actions and the loading screen.
[THEMES.md](THEMES.md) lists every key.

#### Ready-made themes

Themes made for ReBOX are on the [Releases](https://github.com/Reyanon/ReBOX/releases) page under tags named
`theme-<name>` (for example **Pandora**, `theme-pandora`). Download the theme's zip, copy it as it is to
`ux0:data/rebox/themes/`, and choose it in **Settings > Theme**. Each theme release says which ReBOX version it needs.

#### The theme editor

**Open it:** https://reyanon.github.io/ReBOX/editor/ in a web browser on a PC (Chrome, Edge or Firefox). Nothing to
install; it works offline once loaded, and it keeps your work in the browser between visits.

**Make a theme:**
1. **File > New** (or **File > Templates** to start from ReBOX, Snap First, Modern Text, Sunset or Pandora).
2. The stage in the middle is the Vita's screen at 1:1 (960 x 544). Click any part (the header, the tabs, the boards,
   the list, the cursor bar, a button, a picture) and its settings open on the right. Drag to move it, drag a handle to
   resize it, or type the numbers. Shift keeps a picture's shape; Ctrl+click selects several parts.
3. **Insert** (or the **Add** buttons at the left) adds boxes, texts, pictures, the snap, box art, marquee, the group
   bar, the background snap, music, a font and a cursor sound.
4. The **Layers** list at the left sets what is drawn over what: drag the rows, or right-click a part for Bring forward,
   Send backward, Duplicate, Delete and more.
5. The right panel's **Theme** tab holds the colours, the background (neon knobs, gradient), the font, sounds, music, the
   words on the screen and the list's grouping. Its **Buttons** tab gives the list's actions to buttons.
6. The **Loading** tab (next to **Main**) edits the screen shown while a game starts: its background, the game's name,
   the loading text, the spinner and the progress bar.
7. **View** zooms, fits the stage, shows a grid, pauses the neon and holds the preview options (sample pictures, a game
   with or without a snap). **Help** (F1) explains every part.

**Put it on the Vita:**
1. **File > Export ZIP** saves `<id>.zip` with the theme file, a `manifest.json` and its pictures, font and sounds.
2. Copy the zip, as it is, to `ux0:data/rebox/themes/` (VitaShell's FTP or USB).
3. Start ReBOX, open the options (START), **Settings > Theme**, and choose it.

A theme can also be a folder (`ux0:data/rebox/themes/<id>/` with `<id>.json`, `manifest.json` and its files).
**File > Open ZIP** opens a theme to edit it again. Fonts given by name only (installed fonts) are looked for in the
theme's folder, then in `ux0:data/rebox/fonts/`.

### ROM hacks and your own sets

ReBOX runs official MAME sets. A few well-known hacks are built in, and you can add more yourself through a game list.

**Built-in hacks.** Put the hack's zip next to the original game's zip (the parent) in `ux0:data/rebox/roms/`.

| Set | Game | What to put in `roms/` |
|---|---|---|
| `kof98ae` | The King of Fighters '98 Anniversary Edition | `kof98ae.zip` next to `kof98.zip` |
| `xmvsf3v3` | X-Men Vs. Street Fighter 3v3 + DHC, two players | the Fightcade package's `fightcade/xmvsf.zip`, renamed to `xmvsf3v3.zip`, next to `xmvsf.zip` |
| `xmvsf6pd` | X-Men Vs. Street Fighter 3v3 + DHC, six players | the RetroArch 6P package's `system/standard/fbneo/patched/xmvsf6pd.zip`, as `xmvsf6pd.zip`, next to `xmvsf.zip` |

- XMvsSF 3v3 + DHC: both packages patch your own `xmvsf.zip` (Europe 961004).
  - The `roms/xmvsf6pd.zip` the 6P package makes only holds the unchanged files: use the one from `system/standard/`.
  - On the Vita, player 1 plays the whole left team and player 2 the right team.
  - The wide (16:9) version is not supported.

**Adding a hack yourself.** You can add a hack that only changes the contents of some of the original game's files,
such as a colour hack or a rebalance. It takes three steps:

1. Find the original game (the parent) in ReBOX's list and note its set name, for example `xmvsf`.
2. Make a zip with the hack's files, named as you like, for example `myhack.zip`, and put it in `ux0:data/rebox/roms/`
   next to the parent's zip. The hack's zip only needs the changed files: the rest comes from the parent's zip.
3. Add a game list file, for example `ux0:data/rebox/gamelist/my/hacks.json`:

```json
{"name":"Capcom","games":[
 {"rompath":"/roms/myhack.zip","parent":"xmvsf","title":"My XMvsSF hack","publisher":"Hack","year":"1996"}
]}
```

- `"name"` is the tab the game goes in (an existing tab such as `Capcom` or `SNK`, or a new one).
- `"parent"` is the original game's set name. ReBOX runs the hack on the original game's board.
- `"title"` is the name shown in the list. Without it the list shows the parent's title with the set name, for example
  `X-Men Vs. Street Fighter (Europe 961004) [myhack]`.
- Restart ReBOX and the game appears in the list.
- One file can hold any number of games.

**When a hack does not work.** A hack works only if it keeps the original game's files as they are, apart from their
contents. Check these first:

- **File names.** The files in the hack's zip must have the same names as the original's.
  - A file with another name is not used, and the original file is used in its place: the game then runs without
    the hack.
  - Many hacks rename their files. Renaming them back to the original names often makes them work.
- **File sizes.** Each file must be the size of the original file. A hack with bigger or extra files (more memory,
  new graphics banks) will not load correctly or will crash.
- **Different layout.** A hack whose files differ in number or arrangement cannot be added this way.
- **Encrypted boards (CPS2, some Neo Geo games).** The hack must be encrypted like the original. Hacks shared as
  decrypted files will not run.
- **New hardware.** A hack that needs something the real board does not have (a wide screen, more players) needs
  ReBOX itself to change. The XMvsSF six-player hack is built in for that reason.
- **Saves.** A hack shares its saved settings (high scores, EEPROM, NVRAM) with the original game.

If a hack you want does not work this way, ask for it with the "Hack ROM request" form on the Issues page.

### Cheats

ReBOX reads MAME's cheat files (the XML format of MAME's `cheat.7z`) for every board: the cheats act on the main CPU
(68000, Z80, 6809, 6502, SH-2, SH-3, ARM, V30 / V33, V60, i386, TMS34010 and the others). Cheats for a game's other
CPUs (sound CPUs, MCUs) are left out. In a game, open the menu (SELECT + START) and choose *Cheats*.

**Automatic install**

1. In the game list, press START to open the options.
2. Choose *Content Download* > *Cheats*.
3. ReBOX downloads `cheat.zip` (about 8 MB) from the
   [resources release](https://github.com/Reyanon/ReBOX/releases/tag/resources) and puts it in place. The Vita needs
   a network connection.

**Manual install**

1. Download `cheat.zip` from the
   [resources release](https://github.com/Reyanon/ReBOX/releases/tag/resources) on a PC.
2. Copy it, without unpacking it, to this path on the Vita (VitaShell, FTP or USB):

   ```
   ux0:data/rebox/cheats/cheat.zip
   ```

3. Start the game again.

The zip holds one `<set>.xml` per game. A single game's file can also be copied by itself to
`ux0:data/rebox/cheats/<set>.xml` (for example `ux0:data/rebox/cheats/kof98.xml`); it is used before the one in the
zip. A clone without its own file uses its parent's.

Files written by the emulator:

| What | Path |
|---|---|
| Settings and favorites | `ux0:data/rebox/settings.cfg`, `ux0:data/rebox/favorites.cfg` |
| Per-game settings | `ux0:data/rebox/cfg/` |
| Touch button layout | `ux0:data/rebox/touch.cfg` |
| Rear touch layout | `ux0:data/rebox/rear.cfg` |
| NVRAM and EEPROM (high scores, test mode settings) | `ux0:data/rebox/nvram/` |
| Save states | `ux0:data/rebox/states/<set>_<slot>.sav` |

## 6. Usage

**Game list**

| Action | Buttons |
|---|---|
| Start the selected game | Cross (or Circle, see Controls) |
| Change tab (maker) | L / R |
| Scroll a page (themes with a group bar, such as Midnight) | Left / Right |
| Change the group in the group bar | L / R |
| With *Clones* hidden: choose the parent or a clone | Start a game that has clones (Settings > Clone picker) |
| Add / remove favorite | Square |
| Search by ROM name or title | Triangle (again: all games) |
| Filter: Playable / All / Favorites | SELECT |
| Options (Display, Controls, About) | START, or the buttons at the bottom of the screen |

**In game**

| Action | Buttons |
|---|---|
| Lever | D-pad and left stick |
| Buttons 1-6 | Face buttons, L, R (set in Controls, per game if wanted) |
| Coin / Start | SELECT / START |
| Open the in-game menu | SELECT + START, or the PS button |
| Quick save / quick load | SELECT + L / SELECT + R |

The in-game menu provides: Resume, Reset, Save / load state (10 slots), DIP switches, Display, Controls, Cheats,
per-game settings and Select game.

**Controllers.** Controls has a page for each player with its device (Vita, or an external controller) and the
buttons, analog stick, turbo and combo keys of that device. *Input engine* picks Native (the Vita's own controls and
the controllers the system supports), RePad (Bluetooth pads such as the Switch Pro Controller or a DualShock 4 on a
handheld Vita) or VitaControl (when that plugin is installed).

**Touch buttons.** Controls > Touch controls: place on-screen buttons, move and resize them, pick their keys.

**Rear touch.** Controls > Touch controls > Edit touch layout, then SELECT (or Rear at the top): the rear pad's areas, drawn as seen from the front with your fingers on the pad shown. At first its four quarters press L2, R2, L3 and R3; add, move, resize and delete areas and give them any key, as touch buttons. Test (at the top) lights the areas your fingers touch and shows their keys. Map L2 to R3 to game buttons like any other key. Turn it on in Controls > Touch controls (off at first). Touch buttons can press L2 to R3 too.

### External launchers

To start a game directly, write one ROM set name (`diehard`) or one full Vita archive path
(`uma0:/Arcade ROMs/diehard.zip`) to `ux0:data/rebox/rbx_game`, close the file, then launch ReBOX (`RBOX00001`).
A full path can point outside the configured ROM folders and must use the set name as the archive filename,
with a `.zip` or `.7z` extension. ReBOX looks for parent and BIOS ROMs alongside the archive first, then in the
configured ROM folders. The request may end with LF or CRLF and must be shorter than 512 bytes including line endings.
This works in release builds as well as development builds.

ReBOX checks the request once at startup and deletes it before looking up the ROM.
An invalid request, a missing ROM, or failure to delete the request opens the normal game list.
Returning from the game opens the list, and the next normal launch also opens the list.
Launchers should finish writing the request before starting ReBOX; requests written while it is running
are deferred until the next startup. URI launch arguments are not supported by this interface.

## 7. ROM Copy Tool (rebox-romcopy)

`rebox-romcopy` puts the ROM sets ReBOX runs on the Vita's card, instead of copying a whole MAME collection. It works
like clrmamepro: it reads the list of supported sets from the latest ReBOX release, scans the card, and copies or
rebuilds the sets that are missing or incomplete.

**Download.**

| System | File |
|---|---|
| Windows x64 | [rebox-romcopy-v1.2.4-windows-x64.zip](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.4/rebox-romcopy-v1.2.4-windows-x64.zip) |
| macOS (Apple silicon) | [rebox-romcopy-v1.2.4-macos-arm64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.4/rebox-romcopy-v1.2.4-macos-arm64.tar.gz) |
| macOS (Intel) | [rebox-romcopy-v1.2.4-macos-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.4/rebox-romcopy-v1.2.4-macos-x64.tar.gz) |
| Linux x64 | [rebox-romcopy-v1.2.4-linux-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.4/rebox-romcopy-v1.2.4-linux-x64.tar.gz) |

- **Windows**: unzip it anywhere and run `rebox-romcopy.exe`. No installer or runtime is needed. The first time,
  Windows may warn about an unknown publisher: click *More info*, then *Run anyway*.
- **macOS**: extract it, then in Terminal: `xattr -d com.apple.quarantine rebox-romcopy` (the program is not signed;
  without this macOS refuses to open it) and `./rebox-romcopy`. After that a double-click opens it too.
- **Linux**: extract it and run `./rebox-romcopy`. The window needs X11 or Wayland with OpenGL; the folder dialogs use
  the XDG desktop portal.

### What it does

- **The ROM list.** At every start it checks the latest ReBOX release and downloads its `rebox_romlist.json` when it is
  newer than the cached copy. It also tells you when a newer rebox-romcopy is out.
- **Offline.** Without a network it uses the list cached by the last online start (the top line turns orange and says
  so). On the very first start there is no cached list yet: connect once, or press *Open list file...* and pick a
  `rebox_romlist.json` downloaded from a ReBOX release (`--romlist FILE` on the command line).
- **Sources.** Any MAME ROM folders: non-merged, split or merged sets, MAME 0.260 or newer. Subfolders are searched.
  BIOS and device zips (for example `neogeo.zip`) are used as well. Broken zips are skipped with a warning.
- **Scan.** Every supported set gets a status:

  | Status | Meaning |
  |---|---|
  | Complete | already on the card with all its files |
  | Will copy | a source zip has exactly the set's files: it is copied as it is |
  | Will build | the files are spread over several source zips: `<set>.zip` is built from them |
  | Will build (partial) | some files are in no source; written only with the *Partial* option |
  | Cannot complete | files are missing from every source (they are listed) |
  | Unknown | a zip on the card that is no ReBOX set |

- **Fix.** Files are matched by CRC32 and size, so their names and the zips they are in do not matter. Built zips
  are non-merged (parent and BIOS files included), with the file names ReBOX expects. The compressed data is copied
  without recompressing, so it is fast. Each zip is written under a temporary name and renamed when it is complete,
  so a stopped run never leaves a broken zip.

### Step by step (window)

1. **Connect the card.** In VitaShell press SELECT and connect the Vita by USB: the memory card (`ux0:`) appears as a
   drive. Or put the SD2Vita / microSD card in a card reader. FTP is not supported.
2. **Start** `rebox-romcopy.exe`. When a newer version is out, a line at the top offers *Update...*.
3. **Folders.** Add your MAME ROM folders as *Sources* and pick `data/rebox/roms` on the card as the *Target*, for
   example `F:\data\rebox\roms`. The button next to each path opens that folder. The folders are remembered.
4. **Scan** (F5). On the left are the systems, the same tabs as in the Vita app (SNK, Psikyo, Taito ...); on the right
   the sets, with title, manufacturer, board, parent, files and status. Click a column header to sort. Click a system
   to show only its games; its box ticks all of them. The status buttons, the *Genre* dropdown and the search box
   filter the table. The games the latest ReBOX release added are in purple; the *new in vX.Y.Z* button shows only
   them (found by comparing its ROM list with the older releases' lists). *Rating* shows each game's half stars from bestgames.ini (click the stars in the details to give
   your own; each copy writes the ratings to `data/rebox/ratings.txt`, where the Vita app reads them); *Art* shows S,
   B and M for the snap, box art and marquee: bright on the card, dim to fetch.
5. **Pick what to copy.** Tick systems or single sets; the bar at the bottom shows how many are ticked and their size.
   The *Collection* menu saves the ticked sets with the folders and options (a `.rbxcol` file) and opens them again;
   the collection open when the program closed opens again (and is scanned) at the next start.
6. **Copy.** *Copy checked (N)* writes the ticked sets; with none ticked the button is *Copy all needed*. A
   double-click copies one set. Right-click a set or a system for more: copy it, get its artwork only, tick or untick,
   open the target folder.
7. **Artwork.** With *Artwork* on, snaps, box art and marquees from
   [libretro-thumbnails](https://github.com/libretro-thumbnails/MAME) are saved next to the ROM folder
   (`data/rebox/snap`, `boxart`, `marquee`), shrunk to at most 512 px. A set already on the card gets only the pictures
   it lacks. Pictures are kept on the PC too, so each one is downloaded once. The selected set's pictures are shown at
   the bottom; click one to see it large.
8. **Settings** has the other options: *No clones*, *Partial* (also write sets that stay incomplete), *Verify* (check
   the CRCs of every written zip), the artwork kinds
   and a folder for each, the ROM list, *Save report...* and *Check for updates*.
9. **Stop** (Esc) cancels at any time; the zip being written is removed.
10. When it is done, eject the card (or close the USB connection in VitaShell) and start ReBOX. ReBOX finds the new
    games by itself.

### Command line

Any argument runs it without the window. Folders that are not given come from the last run.

```
rebox-romcopy -s D:\mame\roms -t F:\data\rebox\roms --dry-run      # show the plan only
rebox-romcopy -s D:\mame\roms -s D:\mame\bios -t F:\data\rebox\roms  # copy what is missing
rebox-romcopy -s D:\mame\roms -t F:\data\rebox\roms --sets pbobble,bublbobl,rastan
```

| Option | |
|---|---|
| `-s, --source DIR` | a MAME ROM folder (repeat for more) |
| `-t, --target DIR` | the ReBOX roms folder |
| `-n, --dry-run` | scan and show the plan, write nothing |
| `--sets a,b,c` | only these sets |
| `--tabs snk,psikyo` | only the sets of these systems (the Vita app's tabs) |
| `--art snap,boxart,marquee` | also get this artwork for the sets on the card |
| `--snap-dir DIR`, `--boxart-dir DIR`, `--marquee-dir DIR` | save that artwork in this folder |
| `--no-clones` | parent sets only |
| `--partial` | also write sets that stay incomplete, when they gain files of their own |
| `--verify` | unpack every written zip and check the CRCs |
| `--report FILE` | write the full lists to a text file |
| `--romlist FILE` | use this `rebox_romlist.json`; `--offline` uses the cached list |
| `-j, --jobs N` | zips read at the same time while scanning (default 4) |

On Windows the program is a window app, so `cmd` and PowerShell do not wait for it. Use `start /wait rebox-romcopy ...`
or pipe its output (`| more`).

**ROM managers.** Every ReBOX release also has `rebox.dat`, a Logiqx DAT of the supported sets, for clrmamepro,
RomVault and other ROM managers.

## 8. Building from Source

Builds are done on Linux or WSL (Ubuntu 24.04 is used for development).

### Prerequisites

```bash
sudo apt install -y build-essential cmake ninja-build git python3
```

- [VitaSDK](https://vitasdk.org/) with `libvita2d`, `libpng`, `libjpeg-turbo`, `zlib` and `mbedtls`
  (`vdpm` install-all), `VITASDK` set.

### PS Vita

```bash
bash tools/build.sh vita Release -DRBX_LOG=OFF   # build-vita/eboot.bin and build-vita/rebox.vpk
```

## 9. Project Layout

```
src/core/            shared core: front-end API, ROM loader (zip, CRC), MAME input ports and DIP switches, save states
  cpu/ sound/        CPU cores and sound chips shared by the makers
  machine/ video/    shared devices and video chips
  capcom/ taito/ sega/ ...   one module for each maker: board drivers, custom chips, generated tables
  psx/               the PS1 core (from PCSX-ReARMed) of the Sony ZN and Namco System 10 / 11 / 12 boards
vita/                PS Vita port: frontend, video output (libvita2d), kernel helper, RePad, LiveArea assets
vita/res/gamelist/   the game lists shipped in the release zip
romcopy/             the ROM copy tool (Rust, egui window and command line)
```

## 10. Accuracy and Testing

- Every performance change is checked against a desktop test harness (kept in the development tree): frame and
  audio hashes are compared before and after over thousands of frames.
- Each game must run the same after another game was played: the drivers' and chips' state is reset on every start,
  and switching between sets of a board is checked against the hashes of a fresh start.
- Sound in play (coin, start, a few seconds of play) is recorded and compared with MAME's output for the same input.
- Speed is measured on a Vita in play, with frame time and audio underrun counters.

## 11. License and Credits

**License.** ReBOX is distributed under the [GNU General Public License, version 3](LICENSE).
- The ReBOX code and the parts ported from MAME are GPL-2.0-or-later or BSD-3-Clause, as stated at the top of each file.
- The PS1 core in `src/core/psx/` comes from PCSX-ReARMed; only its GPL-2.0-or-later files (or files under a more
  permissive compatible license) are used.
- The ST-V core in `src/core/sega/stv/` comes from Yabause and YabaSanshiro, GPL-2.0-or-later.
- Musashi and superzazu/z80 are MIT, ymfm is BSD-3-Clause, minimp3 is public domain (CC0).

The original copyright headers are kept in all imported sources.

**Credits**
- [MAME](https://www.mamedev.org/) developers: board drivers, video and sound chips, CPU cores, ROM definitions and
  hardware research.
- [Musashi](https://github.com/kstenerud/Musashi) (Karl Stenerud), [superzazu/z80](https://github.com/superzazu/z80),
  [ymfm](https://github.com/aaronsgiles/ymfm) (Aaron Giles), [minimp3](https://github.com/lieff/minimp3) (lieff).
- [PCSX-ReARMed](https://github.com/notaz/pcsx_rearmed) (notaz and the PCSX teams): the PS1 core, its dynamic
  recompiler, GPU and SPU.
- [Yabause](https://github.com/Yabause/yabause) (Guillaume Duhamel, Theo Berkau and the Yabause team) and
  [YabaSanshiro](https://github.com/devmiyax/yabause) (devMiyax): the ST-V core and its SH-2 dynamic recompiler.
- [catver.ini and bestgames.ini](https://github.com/AntoPISA/MAME_SupportFiles) (AntoPISA): game genres and ratings.
- [VitaSDK](https://vitasdk.org/), [libvita2d](https://github.com/xerpi/libvita2d) (xerpi),
  [Mbed TLS](https://github.com/Mbed-TLS/mbedtls), [libpng](https://github.com/pnggroup/libpng),
  [libjpeg-turbo](https://github.com/libjpeg-turbo/libjpeg-turbo), [zlib](https://zlib.net/).

**Trademarks.** All company names and game titles are trademarks of their respective owners.
This project is not affiliated with or endorsed by any of them or any rights holder. No ROM images, game graphics or
logos are included in this repository or in the release packages.

## 12. Support

If you enjoy ReBOX, you can support its development on [Patreon](https://www.patreon.com/Reyanon) or Ko-fi:

<a href="https://ko-fi.com/reyanon"><img src="https://ko-fi.com/img/githubbutton_sm.svg" alt="Support me on Ko-fi"></a>

Support is for the emulator work only.

**ROMs are never provided, to anyone, including supporters.** Do not ask for them.
