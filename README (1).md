# Tableau de bord pour une application automobile – STM32 / Réseau CAN

Réseau CAN 500 kbit/s (ISO 11898) à 3 nœuds STM32 : un calculateur moteur DC en boucle fermée (régulateur PI), un calculateur capteurs et un combiné LCD faisant office de tableau de bord. Firmware en C sous FreeRTOS (STM32CubeIDE, HAL).

> Projet académique – Génie Systèmes Embarqués, ENIS – 2026

---

## Objectifs

- Concevoir un réseau CAN multi-nœuds fiable à 500 kbit/s.
- Asservir la vitesse d'un moteur DC avec un régulateur PI et un retour encodeur.
- Acquérir des capteurs sur un nœud dédié et afficher les valeurs et les alertes sur le tableau de bord LCD.
- Superviser le bus depuis un PC (Python / SavvyCAN).

## Architecture

```
┌──────────────────┐     ┌──────────────────┐     ┌──────────────────┐
│ Nœud 1           │     │ Nœud 2           │     │ Nœud 3           │
│ Calculateur      │     │ Calculateur      │     │ Tableau de bord  │
│ moteur DC        │     │ capteurs         │     │ (combiné LCD)    │
│ PI + PWM +       │     │ VL53L0X (dist.)  │     │ Affichage +      │
│ encodeur         │     │ LSM6DSL (accél.) │     │ alertes          │
│                  │     │ Potentiomètre    │     │                  │
└────────┬─────────┘     └────────┬─────────┘     └────────┬─────────┘
         │                        │                        │
═════════╧════════════════════════╧════════════════════════╧═════ Bus CAN 500 kbit/s
                                  │
                         Supervision PC (SavvyCAN / Python)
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
