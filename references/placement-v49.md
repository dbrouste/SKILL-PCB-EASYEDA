# Moteur de placement PCB V4.9

Les programmes sont autonomes (Python 3, bibliothèque standard), sous `scripts/pcb-placement/`. Les exporteurs JS utilisent l'API EasyEDA Pro ; les scripts Python travaillent hors ligne, sans écrire dans le projet. Utiliser une copie de travail hors du skill pour les entrées et sorties, sans réécrire le moteur à chaque demande.

## Préparer la géométrie

1. Sélectionner explicitement le PCB, confirmer le projet, le nombre de couches, les unités et la référence. Sauvegarder l'état exact initial et vérifier la sauvegarde. Exécuter `export_geometry.js` et `export_physical_geometry.js` en lecture seule via le Bridge ou CLI documenté, sur le même PCB sans modification intermédiaire. Extraire les objets de résultat JSON, vérifier IDs/pads/positions/réseaux/couches et enregistrer `geometry-raw.json`, `physical.json`.
2. Enrichir : `python <moteur>/enrich_geometry.py geometry-raw.json physical.json --out geometry-enriched.json`.
3. Construire les paramètres propres au projet (ne pas inventer les classes ni les valeurs mécaniques). `examples/config.json` est un exemple synthétique minimal, pas une configuration industrielle.
   - `config.json` (`placement-config-v1`) : contour rectangulaire en mil natifs Y vers le haut, rectangles keepout, liste explicite des composants SMD mobiles et non verrouillés, `component_gap_mm`, `edge_clearance_mm`, `net_weights`, `require_physical_geometry:true`. Eléments traversants, fixations, connecteurs imposés et faces conservés. Contours non rectangulaires et contraintes non modélisées : ne pas extrapoler.
   - `groups.json` (`placement-groups-v2`) : `step_mm`, `passes`, `groups` avec `id`, `members`, `links` (paires de pads sur le même réseau, chacune `[refA,padA,refB,padB]`).
   - `electrical.json` (`placement-electrical-v3`) : métriques pertinentes et vérifiées du schéma : `loops` (id, pads [ref,pad], weight), `critical_links` (id, pads, weight), `separation` (id, sensitive, aggressors, target_mm, weight). Prévoir au moins une métrique électrique réelle, pas de faux lien. `return_access` concerne des vias réellement identifiés.
   - `routing.json` (`placement-routing-v4`) : `pitch_mm`, `trace_width_mm`, `clearance_mm`, `via_diameter_mm`, `via_penalty_mm`, `bottom_weight`, `max_expansions`, `plane_nets`, `priority_nets`. Simulateur à deux faces signal, largeur/espacement simplifiés ; ne pas l'utiliser pour déclarer un routage multicouche, une impédance ou des règles constructeur validées.
   - `classes.json` (`placement-net-classes-v43`) : `analog`, `logic`, `power`, `excluded`, listes disjointes couvrant exactement tous les réseaux non vides, les exclus correspondant exactement à `plane_nets`. Exclusion d'un plan du coût de routage ne signifie pas qu'il est électriquement facultatif.
   - `blocks.json` (`placement-blocks-v45`) pour mouvements analogiques explicites : `additional_movable_refs`, `blocks` avec `id`, `anchor`, `members`, et configuration étendue compatible.
4. Préparer un modèle sans ancien routage : `python <moteur>/prepare_unrouted.py geometry-enriched.json config.json electrical.json --out-dir clean`. Examiner le manifeste, préserver les pastilles traversantes et les vias/éléments fonctionnels ; ce script ne supprime rien dans l'éditeur. V4.9 exige un modèle sans anciens vias. En présence de vias imposés ou cuivre non classé, revoir la portée plutôt que les écarter silencieusement.

## Calculer avant d'appliquer

Remplacer `<moteur>` par le chemin absolu du dossier de scripts. Exécuter depuis le répertoire de travail. Fournir des chemins différents pour les sorties.

**Placement initial** : après implantation fonctionnelle légale, détecter et optimiser les binômes :

```bash
python <moteur>/optimize_parallel.py clean/geometry.json clean/config.json groups.json clean/electrical.json routing.json classes.json --out placement.json --rounds 2 --trials 18
```

Ce mode est un aperçu initial sur une géométrie légale, pas un placeur complet depuis une netlist sans coordonnées. Il optimise les paires parallèles, ne revalide pas un routage ; en cas de besoin, compléter le placement général avant de figer les blocs et auditer la routabilité :

```bash
python <moteur>/audit_routing.py clean/geometry.json clean/config.json routing.json --proposal placement.json --out audit.json
```

**Reprise** : à partir d'une proposition routée simulée V4.7/V4.8 compatible (contenant `route_after` et les SHA-256 des mêmes entrées), raffiner avec V4.9 :

```bash
python <moteur>/optimize_parallel.py clean/geometry.json clean/config.json groups.json clean/electrical.json routing.json classes.json precedent.json --out parallel.json --rounds 2 --trials 18
```

Après V4.9, `optimize_alternating.py` (configuration et bloc explicite compatibles, hashes identiques) conserve les binômes alignés et teste leurs déplacements/rotations rigides en plus des autres blocs. `optimize_rotations.py` conserve également ces binômes, en optimisant les autres passifs éligibles. Ne pas utiliser une ancienne passe individuelle qui ignore la métadonnée `parallel_blocks` après avoir figé les binômes. Consulter `--help` pour chaque programme. Les résultats de l'audit ou du mode placement-only ne sont pas une proposition routée compatible ; ne pas inventer de champs manquants.

Pour une proposition routée simulée finale, extraire les transitions :

```bash
python <moteur>/extract_via_plan.py clean/geometry.json clean/config.json routing.json parallel.json --out via-plan.json
```

## Interpréter et vérifier

- Détection par paire non ordonnée de deux nets différents, même face et passifs R/C/L/FB à deux pads mobiles. Appariement local disjoint, rayon configurable par `--radius-mm` (3,5 mm par défaut). Groupes éloignés conservés séparés. Réseaux de plan pris en compte dans l'alignement local uniquement, pas dans le coût global.
- Lire `parallel_groups`, `parallel_blocks` (un binôme non aligné est explicitement signalé), `changes`, les métriques et avertissements. Comparer les longueurs dans le même périmètre, la couverture, les vias, les gardes électriques et géométriques. Les budgets de recherche sont bornés, pas de garantie d'optimum.
- L'application dans EasyEDA doit être séparée : relecture du document exact, comparaison des positions de départ et des identités/pads, sauvegarde, modifications par lot réversible, relecture, sauvegarde. En mode placement seul, ne pas router ni remettre les anciens vias. Vérifier les contraintes de montage et les plans avant la fabrication.
- Les programmes de simulation ne remplacent ni DRC du logiciel, ni contrôle du plan de masse, ni mesure électrique. Le plan simulé de vias est une proposition, jamais une liste de vias à recréer aveuglément aux positions historiques.

## Provenance

CadMust-Neo, MIT (Remi Blokker), moteur fourni dans `cadmust/`, licence `cadmust/LICENSE`. Exporteurs EasyEDA adaptés de lceda-pcb-automation, MIT (Soren Qin), licence `LICENSE-LCEDA`. Code V4.9 et dépendances conservés ; les benchmarks spécifiques au projet ne sont pas intégrés au skill.
