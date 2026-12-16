# Tableau de bord pour une application automobile – STM32 / Réseau CAN

Réseau CAN 500 kbit/s (ISO 11898) à 3 nœuds STM32 : un calculateur moteur DC en boucle fermée (régulateur PI), un calculateur capteurs et un combiné LCD faisant office de tableau de bord. Firmware en C sous FreeRTOS (STM32CubeIDE, HAL).

<img src="montage.jpg" alt="Montage du projet" width="600">
![STM32](https://img.shields.io/badge/MCU-STM32-03234B?logo=stmicroelectronics&logoColor=white)
![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS-2E7D32)
![CAN](https://img.shields.io/badge/Bus-CAN%20500%20kbit%2Fs-D32F2F)
![Langage C](https://img.shields.io/badge/Langage-C-00599C?logo=c&logoColor=white)
![Statut](https://img.shields.io/badge/Projet-acad%C3%A9mique%20ENIS%202026-6A1B9A)

> Projet académique – Génie Systèmes Embarqués, ENIS – 2026

---

## Objectifs

- Concevoir un réseau CAN multi-nœuds fiable à 500 kbit/s.
- Asservir la vitesse d'un moteur DC avec un régulateur PI et un retour encodeur.
- Acquérir des capteurs sur un nœud dédié et afficher les valeurs et les alertes sur le tableau de bord LCD.
- Superviser le bus depuis un PC (Python / SavvyCAN).

## Architecture

![Schéma bloc de l'architecture](schema_bloc.svg)

### Boucle de régulation du moteur

```mermaid
flowchart LR
    P["Potentiomètre<br/>(nœud 2)"] -->|"Consigne via CAN"| C(("Σ"))
    C -->|"Erreur"| PI["Régulateur PI"]
    PI -->|"Rapport cyclique"| PWM["PWM + driver"]
    PWM --> M["Moteur DC"]
    M --> E["Encodeur"]
    E -->|"Vitesse mesurée"| C
    E -->|"Vitesse via CAN"| D["Tableau de bord<br/>(nœud 3)"]
```

### Flux de données sur le bus

```mermaid
flowchart LR
    N2["Nœud 2<br/>Capteurs"] -->|"Consigne, distance, accélération"| BUS{{"Bus CAN<br/>500 kbit/s"}}
    N1["Nœud 1<br/>Moteur"] -->|"Vitesse, PWM, alertes"| BUS
    BUS --> N1
    BUS --> N3["Nœud 3<br/>Tableau de bord"]
    BUS --> PC["Supervision PC<br/>SavvyCAN / Python"]
```

| Nœud | Rôle | Matériel |
|------|------|----------|
| 1 – Calculateur moteur | Boucle fermée, régulateur PI, PWM, retour encodeur | Carte STM32, driver moteur DC, encodeur |
| 2 – Calculateur capteurs | Acquisition distance, accélération, consigne | Carte STM32, VL53L0X, LSM6DSL, potentiomètre |
| 3 – Tableau de bord | Affichage des mesures et des alertes | Carte STM32, écran LCD |

## Trames CAN

| Trame | Émetteur | Contenu | Émission |
|-------|----------|---------|----------|
| Consigne | Nœud 2 | Consigne de vitesse (potentiomètre) | Périodique |
| Mesures | Nœud 2 | Distance (VL53L0X), accélération (LSM6DSL) | Périodique |
| État moteur | Nœud 1 | Vitesse mesurée, rapport cyclique PWM | Périodique |
| Alertes | Nœud 1 / 2 | Alertes affichées sur le tableau de bord | Sur événement |

## Firmware

- Langage : C, STM32CubeIDE, bibliothèque HAL.
- Système temps réel : FreeRTOS.
- Tâches principales :
  - **Acquisition** : lecture des capteurs et de la consigne.
  - **CAN** : émission et réception des trames.
  - **Affichage** : mise à jour du LCD et des alertes.
- Régulation : régulateur PI de vitesse, avec retour encodeur et commande par PWM.

## Résultats

| Mesure | Valeur |
|--------|--------|
| Débit du bus CAN | 500 kbit/s |
| Dépassement de la vitesse (échelon de consigne) | < 10 % |
| Temps de réponse | ≈ 200 ms |

## Supervision PC

Les trames du bus sont capturées avec SavvyCAN et exportées en CSV, puis analysées avec Python.

## Compiler et flasher

1. Ouvrir le projet du nœud voulu dans **STM32CubeIDE** (`File → Import → Existing Projects`).
2. Compiler avec `Project → Build`.
3. Flasher la carte avec `Run`, via ST-Link.
4. Répéter pour chaque nœud, puis relier les trois cartes au bus CAN (terminaisons 120 Ω aux deux extrémités).

## Auteur

**Haythem Nafti** – Élève ingénieur en Génie Systèmes Embarqués, ENIS
[LinkedIn](https://linkedin.com/in/haythem-nafti) · naftihaythem22@gmail.com
