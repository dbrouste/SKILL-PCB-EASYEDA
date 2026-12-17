---
name: easyeda-pcb
description: Créer, auditer, optimiser le placement et router un PCB dans EasyEDA Pro depuis un schéma, une netlist ou une carte existante. Choisir l’empilage, optimiser les positions et rotations des empreintes à partir de leurs pastilles, gérer les pistes, vias et plans de cuivre, contrôler la qualité électrique, mécanique et la fabricabilité avant export.
---


# Placement et routage PCB dans EasyEDA Pro

## 1. Cadrer la carte

- Si le nombre de couches cuivre souhaité est absent, poser d’abord la question « Combien de couches cuivre veux-tu pour ce PCB ? » Proposer 2 et 4 si utile. Pour une reprise, lire le nombre de couches et demander s’il faut le conserver, sauf préférence explicite. Attendre la réponse avant de fixer l’empilage ou de modifier la carte ; poursuivre l’inspection en lecture seule.
- Identifier le schéma/netlist de référence, le PCB cible et la portée : placement seul, optimisation ciblée, routage ou audit. Relever les contraintes existantes puis demander uniquement celles qui empêchent une décision fiable : contour, fixation, connecteurs, boîtier, fabricant/procédé, courant, impédance, accès et assemblage.
- Confirmer par lecture le projet et le document actifs, les couches, unités, objets verrouillés et éléments à préserver. Vérifier la correspondance schéma–empreintes–broches–réseaux ; examiner les différences de synchronisation avant application. Ne jamais modifier la netlist ou permuter les broches pour faciliter le routage sans autorisation explicite.
- Utiliser les opérations documentées du Bridge ou de l’éditeur réellement disponibles ; ne pas inventer de commande. Si l’édition est inaccessible, fournir un plan de modifications avec positions, orientations et motifs, sans prétendre que la carte a été modifiée.
- Fixer les règles par classe de réseau selon les capacités fabricant et les besoins électriques : largeur, espacement, vias, anneaux, retrait des bords, contraintes d’impédance, longueur et courant. Vérifier l’empilage réel avant calcul d’impédance. Documenter toute hypothèse provisoire. Consulter l’annexe de conception incluse à la fin de ce document pour l’empilage et les cas sensibles.

## 2. État initial et placement fonctionnel

1. Relever la géométrie réelle : contour, trous, keepouts, empreintes, positions et rotations, faces, pastilles avec leurs réseaux, éléments routés, vias, plans et règles. Identifier les composants fixes, les ancrages mécaniques et les blocs modifiables.
2. Établir un état initial de comparaison adapté à la portée : connexions non réalisées, longueur des pistes existantes, nombre de vias, estimation des liaisons restantes, principaux conflits de routabilité et état DRC si accessible. Conserver une possibilité de retour à l’état initial. Distinguer mesures et estimations.
3. Placer contour, fixations, connecteurs et commandes. Vérifier accès, orientation, volumes en 3D, polarités, hauteur, montage et dégagements. Ne pas déplacer un élément imposé ou verrouillé.
4. Regrouper les composants par fonction et organiser les blocs selon les trajets des signaux et le chemin de retour. Placer d’abord les circuits sensibles, composants imposés par la topologie, découplages, filtres, contre-réactions et composants de puissance. Prévoir le passage des signaux et l’accès aux pastilles avant de densifier.
5. Placer chaque condensateur de découplage en fonction de la broche alimentée, de son retour et des vias/plans réellement accessibles. Minimiser la boucle complète broche–condensateur–retour, pas seulement la distance au boîtier. Suivre les recommandations de placement et de routage des fiches techniques lorsque disponibles.
6. Vérifier courtyards, masque, sérigraphie, repères, dégagements d’assemblage et points de test. Aligner les composants ou rendre les orientations homogènes seulement si cela ne dégrade pas les trajets électriques.

## Moteur de placement V4.9 (scripts locaux)

- Utiliser en priorité le moteur Python fourni dans `scripts/pcb-placement/` pour les calculs et les recherches répétitives de placement. Consulter [le protocole d’utilisation](references/placement-v49.md) pour les exports, la configuration et les commandes ; ne charger le code source que pour diagnostiquer une erreur ou modifier le moteur.
- Respecter l’ordre lexicographique analogique > logique > alimentation, après les contraintes électriques, mécaniques et de retour. Préparer une géométrie de travail sans anciennes pistes ni vias de routage ; préserver les éléments fonctionnels et conserver une sauvegarde exacte. Recréer les vias nécessaires après le routage.
- Dès le placement initial, détecter les passifs partageant exactement deux réseaux. Former des binômes locaux avec les pads de même réseau du même côté ; conserver les découplages éloignés indépendants. Déplacer et tourner les binômes alignés uniquement comme blocs rigides, dans les optimisations ultérieures. Ne pas imposer un alignement qui dégrade une contrainte ou le score prioritaire.
- Terminer par une passe de rotations (16 combinaisons pour chaque paire de passifs voisins éligibles) et accepter les gains locaux à score global équivalent. Protéger les binômes rigides. Utiliser les micro-translations lors de la formation des blocs si un dégagement bloque une orientation.
- Le moteur fournit une proposition et des estimations, sans écrire dans EasyEDA. Vérifier les IDs, positions, réseaux, contraintes, métriques et routabilité avant toute application ; attendre la validation visuelle du placement si demandée. Ne pas assimiler le routage simulé au DRC ni à un PCB fabricable.

## 3. Optimisation géométrique obligatoire avant routage

Ne pas figer le placement directement après l’implantation fonctionnelle. Exécuter cette phase pour un placement nouveau ou modifiable, même si l’utilisateur ne demande pas explicitement l’optimisation. Pour une reprise, limiter la recherche à la zone et aux objets autorisés.

### Construire les candidats

- Utiliser les centres, formes et réseaux des pastilles dans les coordonnées absolues de la carte (transformation de l’empreinte tenant compte de la rotation, de la face et du repère local). Ne pas utiliser seulement les centres des composants. Vérifier quelques coordonnées par relecture de l’éditeur.
- Pour chaque empreinte mobile de la zone, évaluer au minimum les rotations relatives 0°, 90°, 180° et 270°, lorsqu’elles sont permises ; inclure l’orientation existante. Tester d’autres angles uniquement si utiles et compatibles avec les contraintes. Une rotation physique conserve les identités et réseaux des pads ; ne pas échanger les numéros de broches. Ne changer de face que si autorisé.
- Tester des translations locales sur une grille compatible avec le PCB (en tenant compte de la taille du composant, des pas des pads, des espacements et de l’espace libre). Prévoir également des permutations de positions entre voisins compatibles, le rapprochement des pads d’un même réseau et le réalignement de rangées ou blocs.
- Optimiser conjointement les petits groupes électriquement liés : découplage d’un circuit, résistances de contre-réaction, filtres, réseaux identiques, étages répétés. Tester les rotations combinées, non seulement séparées. Exemple : deux passifs VCC/AGND voisins, tester les 16 couples d’orientations orthogonales si toutes sont autorisées ; comparer les accès VCC ET AGND, y compris les connexions aux autres pads et vias.
- Évaluer les candidats en calcul ou en lecture seule avant de modifier l’éditeur. Pour un bloc de plusieurs composants, privilégier les recherches locales, tester en priorité les groupes à fort gain et conserver l’état initial parmi les candidats.
- Écarter toute configuration qui enfreint les contraintes : verrouillage, bord, keepout, collisions, dégagements cuivre/assemblage, accessibilité des pads, face/polarité imposées, règles constructeur et espace de routage minimal. Une impossibilité due à une contrainte fixe doit être signalée, pas contournée silencieusement.

### Évaluer la routabilité et choisir

- Pour chaque réseau, estimer la longueur des connexions par les positions des pads, vias et points d’accès pertinents. Utiliser par exemple un arbre couvrant minimal (distance rectilinéaire ou adaptée au routage autorisé) pour ne pas additionner toutes les paires ni compter plusieurs fois une branche partagée. Tenir compte des obstacles et dégagements : un segment direct bloqué n’est pas un trajet routable. Ne pas confondre cette estimation avec une longueur réelle de piste.
- Pour un réseau de plan, évaluer le trajet local vers le point de connexion au plan et la continuité réelle du plan ; ne pas pénaliser artificiellement la distance entre toutes les pastilles de masse. Vérifier l’accès aux vias et le retour de courant. Si le plan est absent ou non reconstruit, signaler que le résultat est une hypothèse.
- Évaluer aussi la congestion et les passages étroits, l’accès aux pads, les croisements probables sur une même couche, le nombre de transitions/vias nécessaires, les détours, la séparation des signaux sensibles et l’aire des boucles critiques. Un croisement apparent entre deux couches n’est pas automatiquement un conflit.
- Donner la priorité aux contraintes obligatoires, puis aux performances électriques des réseaux critiques (boucles, retours, impédance, contre-réaction, entrées sensibles), puis à la routabilité globale et aux longueurs de piste, congestion et vias. Ne pas raccourcir une liaison au prix d’un retour dégradé, d’un réseau critique moins bon ou d’une piste sous-dimensionnée.
- Si une fonction de coût est utilisée, normaliser les indicateurs sur des échelles pertinentes et pondérer selon les classes de réseau. Documenter les critères, poids et hypothèses ; ne pas inventer des gains chiffrés. Comparer les mêmes métriques et le même périmètre pour tous les candidats. L’objectif de réduire les vias ne doit pas pénaliser ceux nécessaires au découplage, au retour ou à la puissance.
- Rechercher d’abord les améliorations locales par rotations et translations, puis les améliorations conjointes par bloc et enfin vérifier les interactions avec les blocs voisins. Retenir la meilleure configuration admissible, y compris l’état initial si aucune amélioration n’est démontrée. Répéter des passes jusqu’à stabilisation ou limite d’itérations/temps adaptée à la taille de la carte ; indiquer si la recherche a été partielle. Ne pas prétendre à un optimum global.

### Appliquer et contrôler

- Appliquer les gains retenus par lots réversibles. Relire les empreintes et pads déplacés (identifiants, réseaux, positions, orientations, faces) ; vérifier les restrictions, dégagements et accès.
- Sur un PCB déjà routé, inventorier les pistes et vias affectés avant tout déplacement, préserver les éléments hors portée et verrouillés. Ne déplacer qu’avec un plan de reroutage réalisable ; restaurer l’état précédent si le remplacement ne respecte pas la connectivité ou dégrade les réseaux critiques. Si la portée est « placement seul », signaler les connexions existantes qui nécessiteraient une reprise au lieu de les casser silencieusement.
- Vérifier les métriques avant/après, inspecter visuellement les blocs, les accès aux plans et les passages. En cas de gain non confirmé, corriger ou annuler. Ne pas considérer l’alignement esthétique comme motif suffisant.
- Avant de lancer le routage, faire une dernière passe sur tous les passifs mobiles de la zone, en particulier les condensateurs et les résistances à connexions courtes. Consigner les améliorations réalisées et les contraintes qui justifient les orientations conservées. Si une lecture géométrique manque, documenter les tests non réalisables, sans les déclarer effectués.

## 4. Router et optimiser

1. Router d’abord les liaisons critiques : découplage, conversion de puissance, entrées sensibles, contre-réactions, horloges, paires différentielles et liaisons contraintes. Prévoir tôt les chemins d’alimentation et les retours. Router ensuite les signaux ordinaires.
2. Suivre chaque réseau critique avec son chemin de retour. Éviter fentes, étranglements et changements de référence mal raccordés. Près d’un changement de couche entre deux références GND, prévoir un via de retour si nécessaire ; si la référence change de potentiel, vérifier la transition selon les recommandations applicables. Ne pas scinder la masse analogique/numérique par défaut.
3. Appliquer largeur, espacement, longueurs et transitions par classe de réseau ; vérifier la dimension des pistes et vias pour courant, chute de tension et échauffement. Respecter la géométrie et les transitions nécessaires à l’impédance. Vérifier procédé et règles avant via dans une pastille.
4. Privilégier les trajets directs, sans zigzags superflus, avec des entrées de pads adaptées. Éviter de faire passer des pistes entre des pads si une orientation ou un passage alternatif donne une meilleure solution. Ne pas réduire inutilement la largeur ou l’espacement pour contourner un mauvais placement.
5. Si un routage impose un détour, des vias évitables, un dégagement de plan gênant ou une boucle critique trop grande, revenir localement à l’optimisation du placement et comparer les solutions. Utiliser l’autoroutage, si disponible, après les liaisons critiques puis contrôler son résultat. Ne pas dégrader un trajet validé simplement pour optimiser la longueur totale.
6. Faire les modifications par lots réversibles, relire la géométrie et la connectivité réellement créées. Avec le Bridge, limiter les lectures aux objets/couches/zones nécessaires et agréger les grandes listes.
7. Couler puis reconstruire les zones cuivre après chaque changement pertinent. Vérifier connexions, priorités, freins thermiques, îlots et passages étroits ; tenir compte des dégagements autour des vias et des éventuelles zones isolées. Ne pas confondre recouvrement graphique et raccordement électrique réel.

## 5. Gérer les vias

- Relever pour chaque via concerné l’identifiant, le réseau, la position, les couches traversées, le diamètre, le perçage et le verrouillage. Identifier les pistes, plans et fonctions électriques ou thermiques qui en dépendent. Préserver les vias verrouillés.
- Ajouter un via uniquement pour une fonction identifiée : transition nécessaire, retour GND proche d’une transition entre références GND, découplage court, couture utile entre zones GND, puissance ou thermique. Dimensionner le nombre et la géométrie selon le besoin. Vérifier que les vias de couture relient réellement les zones après reconstruction du cuivre.
- Comparer le placement des vias avec la position des pads ; optimiser conjointement les accès au plan et le placement des composants pour réduire les boucles et les détours. Ne jamais déplacer un via vers une zone inaccessible ou en violation des règles.
- Déplacer ou supprimer un via devenu inutile après reroutage, réellement orphelin ou gênant pour le dégagement, si sa fonction reste assurée. Créer d’abord le trajet de remplacement lorsqu’il assure une connexion ou un retour utile. Supprimer une branche résiduelle seulement après identification de ses connexions. Employer les opérations documentées et relire le lot modifié.
- Appliquer les règles de fabrication et d’assemblage : couches traversées, perçage, anneau, espacement, bord, keepout, masque et distance aux pads à souder. Vérifier le procédé fabricant avant via dans une pastille. Inspecter l’effet des antipads sur la continuité des plans.
- Après chaque lot, reconstruire le cuivre, vérifier la connectivité, les retours et le DRC pertinent. Corriger ou annuler les dégradations. Résumer les ajouts, déplacements et suppressions ainsi que leurs motifs.

## 6. Vérifier et livrer

- Après chaque reprise et avant livraison, rechercher les extrémités de piste en impasse, segments isolés et branches résiduelles. Vérifier la continuité réelle sur le même réseau : jonctions en T, pads, vias et zones de cuivre reconstruites. Terminer une liaison inachevée ou retirer le cuivre superflu jusqu’à la dernière jonction utile, puis vérifier les vias orphelins. Autoriser une extrémité libre uniquement pour une fonction électrique intentionnelle et documentée (ex. antenne PCB, stub RF conçu comme tel). Viser zéro impasse non justifiée ; distinguer toute liaison encore à router.
- Reconstruire le cuivre et vérifier la netlist/connectivité finale, y compris courts-circuits, réseaux incomplets et raccordements aux zones. Exécuter le DRC complet avec les règles du projet ; corriger les violations ou documenter les dérogations justifiées et acceptées. Ne pas masquer une erreur en assouplissant les règles. Indiquer les contrôles indisponibles.
- Inspecter chaque couche et les deux faces : retours continus, chemins critiques, polarités, dégagements bord/perçage, courtyards, masque, sérigraphie, keepouts et accès de montage. Examiner les volumes et collisions en 3D si les modèles sont disponibles. Le DRC ne garantit pas la qualité électrique, thermique ou mécanique : les examiner séparément.
- Sur un placement seul, ne pas exiger zéro réseau non routé ni déclarer la carte prête à fabriquer ; livrer les résultats de placement, difficultés anticipées et les contrôles restant après routage.
- Enregistrer dans le projet cible et relire l’état enregistré. Fournir un bilan synthétique : nombre de couches, portée et état réel, composants déplacés/tournés avec motifs, comparaison avant/après (longueurs estimées ou mesurées distinctement, vias, croisements ou congestion si évalués, retours critiques), réseaux non routés, DRC et dérogations, impasses, hypothèses et contrôles restants.
- Si fabrication demandée, inspecter les Gerbers et fichiers de perçage générés, y compris contour, couches, masque, perçages métallisés/non métallisés et correspondance avec le projet. Ne déclarer la carte prête que si les contrôles nécessaires sont réalisés et les éventuelles dérogations acceptées.

---

# Annexe de conception

# Empilage et cas de routage

## Deux couches cuivre

- Placer l’essentiel des signaux sur la face composants et viser une référence GND aussi continue que possible sur l’autre face. Évaluer chaque traversée de la face de référence selon l’effet cumulé des pistes sur les retours, surtout sous les signaux rapides. Tenter d’abord un ajustement du placement ou un passage court hors des zones critiques. Si nécessaire et compatible avec l’assemblage, un strap ou un 0 Ω sur la face composants peut préserver la continuité de masse.
- Si la contrainte de deux couches bloque une implantation acceptable, décrire le conflit concret et proposer un placement différent ou un empilage plus riche. Garder le nombre demandé jusqu’à décision de l’utilisateur.

## Quatre couches et plus

- Considérer par exemple L1 signaux et composants, L2 GND continu, L3 distribution d’alimentation, L4 signaux auxiliaires. Adapter L3 et L4 aux signaux réellement présents. Si L4 transporte des signaux rapides, prévoir une référence adjacente continue et vérifier les transitions. Un second plan GND peut être préférable à une couche d’alimentation fragmentée.
- Au-delà de quatre couches, travailler sur un empilage réel, avec des plans de référence adjacents aux couches de signaux critiques. Vérifier diélectriques, épaisseur de cuivre et géométries d’impédance auprès du fabricant. Vérifier le chemin de retour lorsqu’une piste change de couche.

## Placement par type de circuit

- **Analogique et ADC** — Regrouper fonctionnellement les blocs, maintenir les retours numériques bruyants à distance des entrées et références sensibles, et suivre les exigences des fiches techniques pour AGND/DGND. Éviter de scinder la masse par défaut. Pour un préampli, minimiser l’aire de la boucle de contre-réaction et la longueur du nœud inverseur. Préserver les entrées haute impédance du couplage et tenir compte des capacités parasites. Pour un ADC SPI, traiter SCLK selon la vitesse des fronts et placer découplage et filtre d’entrée selon les fiches techniques.
- **Alimentation à découpage** — Repérer les boucles à fort di/dt et les nœuds à fort dv/dt à partir de la topologie et du layout de référence. Réduire les boucles, contrôler la surface du nœud SW et éloigner le retour de la contre-réaction. Dimensionner pistes et vias en fonction du courant, de la chute de tension, du cuivre et de l’échauffement.
- **RF, horloges et interfaces rapides** — Appliquer le keepout de l’antenne du module sur les couches prescrites et vérifier l’effet du boîtier. Pour une paire différentielle, maintenir la géométrie et la référence, limiter les dissymétries de transition et appliquer le budget de skew de l’interface. Vérifier les contraintes d’ESD et le trajet du courant au voisinage des connecteurs.
- **Pastilles et montage** — Adapter l’entrée des pistes à la géométrie de l’empreinte. Vérifier l’équilibre thermique aux deux bouts des petits passifs, la distance entre vias ouverts et pastilles à souder, le masque, et l’ancrage mécanique des connecteurs. Garder un aspect régulier tant que la géométrie sert les contraintes électriques et d’assemblage.

## Sources à consulter

- [Hackster — Routage sur deux couches](https://www.hackster.io/news/pcb-friday-two-layer-pcb-routing-strategies-and-tips-1c6b8cfcf5d3)
- [JLCPCB — Placement et routage](https://jlcpcb.com/blog/component-layout-pcb-routing-for-optimal-circuit-performance)
- [Aivon — Routage et fabricabilité](https://www.aivon.com/blog/pcb-design/seven-practical-pcb-routing-rules-for-reliable-layouts-and-manufacturable-boards/)
- [Analog Devices — Conception de PCB à signaux mixtes](https://www.analog.com/en/resources/analog-dialogue/articles/what-are-the-basic-guidelines-for-layout-design-of-mixed-signal-pcbs.html)
- [EasyEDA Pro — Règles de conception PCB](https://prodocs.easyeda.com/en/pcb/design-design-rule/) et [contrôle DRC](https://prodocs.easyeda.com/en/pcb/design-check-drc/)
