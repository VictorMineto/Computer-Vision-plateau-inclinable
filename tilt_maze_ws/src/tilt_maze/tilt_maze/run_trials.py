"""Rejoue une série d'essais, un monde neuf par graine, et résume le CSV."""

import argparse
import csv
from datetime import datetime
import os
from pathlib import Path
import signal
import statistics
import subprocess


def run_trial(level, seed, report, log, wall_timeout, disturbance=False, speed=1.0):
    """Lance un essai. Renvoie False s'il n'a produit aucun bilan à temps."""
    command = ['ros2', 'launch', 'tilt_maze', 'demo.launch.py', f'level:={level}', 'gui:=false',
               f'seed:={seed}', 'evaluate:=true', f'report:={report}',
               f'disturbance:={str(disturbance).lower()}', f'speed:={speed}']
    # Partition propre à l'essai : aucun échange avec un autre Gazebo ouvert.
    environment = {**os.environ, 'GZ_PARTITION': f'tilt_maze_trial_{os.getpid()}_{seed}'}
    with log.open('w') as stream:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   env=environment, start_new_session=True)
        try:
            process.wait(timeout=wall_timeout)
            return True
        except subprocess.TimeoutExpired:
            return False
        finally:
            # Le groupe entier, sinon un serveur Gazebo peut rester orphelin.
            for signal_number in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(process.pid, signal_number)
                    process.wait(timeout=10)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass


def print_summary(report):
    with report.open(encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    print(f'\n{"graine":>6} {"état":>8} {"mesurée":>8} {"durée s":>8} {"méd. mm":>8} '
          f'{"p95 mm":>7} {"images %":>9} {"pertes":>7}')
    for row in rows:
        print(f'{row["graine"]:>6} {row["etat_final"]:>8} {row["reussite_mesuree"]:>8} '
              f'{row["duree_s"]:>8} {row["erreur_mediane_mm"]:>8} {row["erreur_p95_mm"]:>7} '
              f'{row["images_valides_pct"]:>9} {row["pertes_de_suivi"]:>7}')
    successes = [row for row in rows if row['reussite_mesuree'] == '1']
    print(f'\nRéussites mesurées : {len(successes)}/{len(rows)}')
    if successes:
        durations = [float(row['duree_s']) for row in successes]
        print(f'Durée médiane des réussites : {statistics.median(durations):.1f} s simulées')
    mismatches = [row['graine'] for row in rows
                  if row['reussite_annoncee'] != row['reussite_mesuree']]
    if mismatches:
        print('Écart entre réussite annoncée et mesurée, graines : ' + ', '.join(mismatches))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--level', default='maze')
    parser.add_argument('--seeds', type=int, nargs='+', default=list(range(10)))
    parser.add_argument('--disturbance', action='store_true',
                        help='ajoute bruit, flou et lumière variable aux images')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='vitesse de simulation, à réduire sur une machine lente')
    parser.add_argument('--output', type=Path, default=None,
                        help='répertoire des résultats (défaut : results/<date>)')
    parser.add_argument('--wall-timeout', type=float, default=400.0,
                        help='durée réelle maximale d\'un essai, en secondes')
    arguments = parser.parse_args()
    output = arguments.output or Path('results') / datetime.now().strftime('%Y%m%d_%H%M%S')
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    report = output / 'trials.csv'
    if report.exists():
        parser.error(f'{report} existe déjà : choisir un autre --output')
    missing = []
    for seed in arguments.seeds:
        print(f'Essai graine {seed}...', flush=True)
        if not run_trial(arguments.level, seed, report, output / f'seed_{seed}.log',
                         arguments.wall_timeout, arguments.disturbance, arguments.speed):
            missing.append(seed)
    if report.exists():
        print_summary(report)
    if missing:
        print(f'Essais sans bilan (à compter comme échecs) : {missing}')
    print(f'CSV : {report}')


if __name__ == '__main__':
    main()
