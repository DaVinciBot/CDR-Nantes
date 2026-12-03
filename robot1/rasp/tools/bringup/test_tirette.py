#!/usr/bin/env python3
"""Teste l'entrée GPIO de la tirette sans démarrer le robot."""

import time

from gpiozero import Button

# Même broche que PIN_TIRETTE dans robot1/rasp/app.py.
PIN_TIRETTE = 19


def main() -> None:
    """Affiche les changements d'état de la tirette physique."""
    tirette = Button(PIN_TIRETTE, pull_up=True)
    try:
        etat_precedent = tirette.is_pressed
        print(f"Test tirette sur GPIO BCM {PIN_TIRETTE}")
        print("Aucun moteur, Teensy ou LiDAR n'est démarré.")
        etat_initial = (
            "insérée (départ bloqué)"
            if etat_precedent
            else "retirée (départ détecté)"
        )
        print(f"État initial : {etat_initial}")
        print("Insérez ou retirez la tirette pour observer le changement.")
        print("Ctrl+C pour quitter.")

        while True:
            etat_actuel = tirette.is_pressed
            if etat_actuel != etat_precedent:
                etat_precedent = etat_actuel
                if etat_actuel:
                    print("TIRETTE INSÉRÉE : le départ reste bloqué.")
                else:
                    print(
                        "TIRETTE RETIRÉE : condition de départ détectée."
                    )
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\nTest interrompu.")
    finally:
        tirette.close()


if __name__ == "__main__":
    main()
