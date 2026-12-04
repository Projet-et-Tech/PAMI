# PAMI

Micrologiciel STM32 pour un robot mobile à deux moteurs, conçu pour le STM32F411CEU6. L'application actuelle lit les codeurs incrémentaux des moteurs, exécute des boucles PID de régulation de vitesse et estime la pose du robot ainsi que la distance parcourue.

## Fonctionnement actuel

Au démarrage, `main()` initialise la bibliothèque HAL STM32, l'horloge, les GPIO et les timers. Il active la lecture des codeurs sur TIM1 et TIM4, les sorties PWM sur TIM2 ainsi que les interruptions de comparaison de sortie utilisées pour mettre à jour la vitesse et l'odométrie. Le callback d'interruption met à jour les vitesses des moteurs et les sorties PID toutes les 20 ms, et l'odométrie toutes les 10 ms. La cible de test actuelle est de 1 m ; lorsque la distance estimée l'atteint, le micrologiciel met la consigne de vitesse à zéro et désactive les sorties PWM.

La boucle principale est actuellement vide. La consigne de vitesse et la distance cible sont des valeurs de test définies dans `Core/Src/main.c` ; elles ne sont pas encore configurables via une interface.

## Fichiers personnalisés du micrologiciel

Ces fichiers contiennent la logique applicative propre au projet. `main.c` est une structure générée par CubeMX ; le code d'initialisation et de contrôle de l'application se trouve dans ses sections réservées au code utilisateur :

| Fichier | Rôle |
| --- | --- |
| [`Core/Src/Motor/motor.c`](Core/Src/Motor/motor.c) / [`Core/Inc/Motor/motor.h`](Core/Inc/Motor/motor.h) | État des moteurs, mesure de vitesse par codeur et association des timers de codeur et de PWM. |
| [`Core/Src/Asserv/asserv.c`](Core/Src/Asserv/asserv.c) / [`Core/Inc/Asserv/asserv.h`](Core/Inc/Asserv/asserv.h) | Régulateur PID de vitesse avec limitation de la sortie. |
| [`Core/Src/Asserv/odometrie.c`](Core/Src/Asserv/odometrie.c) / [`Core/Inc/Asserv/odometrie.h`](Core/Inc/Asserv/odometrie.h) | Conversion des deltas des codeurs et estimation de la pose et de la distance d'un robot à entraînement différentiel. |
| [`Core/Inc/Utils/conf.h`](Core/Inc/Utils/conf.h) | Périodes d'horloge et de timers, et constantes mécaniques utilisées pour les calculs de vitesse et d'odométrie. |
| [`Core/Inc/Utils/types.h`](Core/Inc/Utils/types.h) | Alias d'entiers de taille fixe utilisés par les modules du micrologiciel. |
| [`Core/Src/main.c`](Core/Src/main.c) | Initialisation de l'application, callback d'interruption des timers, consigne de test actuelle et initialisation des périphériques. |

Le dossier `Drivers/` contient les sources STM32 CMSIS et HAL. La configuration des périphériques est également décrite dans [`STM32Project.ioc`](STM32Project.ioc), et la disposition mémoire du linker dans [`STM32F411XX_FLASH.ld`](STM32F411XX_FLASH.ld).

## Configuration matérielle

La configuration CubeMX cible un STM32F411CEU6. Affectation actuelle des timers et des broches :

| Fonction | Périphérique / broches |
| --- | --- |
| Codeur du moteur 1 | TIM1, PA8 / PA9 |
| Codeur du moteur 2 | TIM4, PB6 / PB7 |
| Sorties PWM des moteurs | TIM2 CH1 (PA0) et CH4 (PA3) |
| Sorties de direction des moteurs | PA1 / PA2 et PA4 / PA5 |
| Horloge système | 100 MHz, générée à partir de l'oscillateur interne HSI et de la PLL |

Avant de connecter le matériel, vérifiez le câblage de la carte à l'aide du fichier `.ioc` et de `Core/Src/stm32f4xx_hal_msp.c`.

## Compilation

Installez CMake 3.22 ou une version ultérieure, Ninja et la chaîne de compilation GNU Arm Embedded (`arm-none-eabi-gcc`, `arm-none-eabi-g++`, `arm-none-eabi-objcopy` et `arm-none-eabi-size`), puis assurez-vous que ces outils sont accessibles via `PATH`.

Pour configurer et compiler la version Debug :

```sh
cmake --preset Debug
cmake --build --preset Debug
```

Pour compiler une version Release optimisée :

```sh
cmake --preset Release
cmake --build --preset Release
```

Les fichiers générés se trouvent dans `build/Debug` ou `build/Release` ; l'image firmware liée porte l'extension `.elf`. Ce dépôt ne définit actuellement aucune procédure de flashage ni de test sur matériel.

## Configuration et étalonnage

Avant tout essai sur le robot, vérifiez les valeurs propres au projet dans `Core/Inc/Utils/conf.h` :

- Rayon des roues et entraxe (`RAYON_ROUE_M`, `ENTRAXE_ROUE`)
- Mode des codeurs, nombre de comptes par tour moteur et rapport de réduction
- Intervalles de mise à jour des timers et décalage des impulsions des codeurs

La consigne de vitesse, les gains PID et la distance cible du test actuel sont initialisés dans `Core/Src/main.c`. Ces valeurs ainsi que les constantes des roues et des codeurs doivent correspondre au matériel pour obtenir une régulation et une odométrie fiables.