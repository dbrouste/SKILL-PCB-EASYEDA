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
