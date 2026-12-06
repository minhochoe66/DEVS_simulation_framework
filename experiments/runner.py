import csv
import os
from multiprocessing import Pool


def run_tasks(tasks, worker, output, fields, processes=os.cpu_count()):
    os.makedirs(os.path.dirname(output), exist_ok=True)
    done = set()
    if os.path.exists(output):
        with open(output, newline="") as f:
            done = {tuple(row[k] for k in fields) for row in csv.DictReader(f)}
    tasks = [t for t in tasks if tuple(map(str, t)) not in done]
    with Pool(processes) as pool, open(output, "a", newline="") as f:
        writer = None
        for row in pool.imap_unordered(worker, tasks):
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=list(row))
                if not done:
                    writer.writeheader()
            writer.writerow(row)
            f.flush()
