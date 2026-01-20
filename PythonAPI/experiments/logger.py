import csv
import os
import time


class ExperimentLogger:
    def __init__(self, filename="experiment_log.csv"):
        self.filename = filename
        self._init_file()


    def _init_file(self):
        file_exists = os.path.isfile(self.filename)
        self.file = open(self.filename, mode='a', newline='')
        self.writer = csv.writer(self.file)
        if not file_exists:
            self.writer.writerow([
                "timestamp",
                "phase",
                "scenario",
                "speed_kmh",
                "event",
                "details"
            ])


    def log(self, phase, scenario, speed, event, details=""):
        self.writer.writerow([
            time.time(),
            phase,
            scenario,
            round(speed, 2),
            event,
            details
        ])
        self.file.flush()


    def close(self):
        self.file.close()
