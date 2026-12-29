"""Evaluation only. Ground-truth snapshots are never returned to the tracker."""

from collections import Counter
from math import dist, sqrt


def rate(n, total):
    return round(n/total, 5) if total else None


class Scorecard:
    def __init__(self):
        self.frames = self.objects = self.detections = self.matches = self.correct = 0
        self.errors2 = 0.
        self.confusion = Counter()

    def observe(self, truth, predictions):
        """One-to-one associations by 3D distance, independent of class, in mm."""
        self.frames += 1
        self.objects += len(truth)
        self.detections += len(predictions)
        pairs = sorted((dist(xyz, (d.x, d.y, d.z)), i, j)
                       for i, (_, xyz) in enumerate(truth) for j, d in enumerate(predictions))
        used, assigned = set(), set()
        for error, i, j in pairs:
            if error > 25:
                break
            if i in used or j in assigned:
                continue
            used.add(i)
            assigned.add(j)
            actual, predicted = truth[i][0], predictions[j].label
            self.confusion[actual+"->"+predicted] += 1
            self.matches += 1
            self.correct += actual == predicted
            self.errors2 += error**2

    def report(self, sim):
        n = len(sim.picks)
        attempts = n+sim.missed
        lifted = sum(bool(p.get("lift_verified")) for p in sim.picks)
        requested = sum(i.label != "other" for i in sim.items)
        sorted_count = sum(sim.counts.values())
        return {
            "perception": dict(frames=self.frames, belt_instances=self.objects,
                               detections=self.detections, matches=self.matches,
                               classification_accuracy=rate(self.correct, self.matches),
                               precision=rate(self.correct, self.detections),
                               recall=rate(self.correct, self.objects),
                               rmse_mm=round(sqrt(self.errors2/self.matches), 3) if self.matches else None,
                               confusion=dict(self.confusion)),
            "grasp": dict(attempts=attempts, secured=n, secured_rate=rate(n, attempts),
                          verified_lifts=lifted, lift_rate=rate(lifted, attempts) if sim.contact_grip else None,
                          losses=sim.grip_losses),
            "sorting": dict(requested=requested, correct=sorted_count,
                            correct_rate=rate(sorted_count, requested),
                            wrong_bin=sum(i.state == "mis_sorted" for i in sim.items),
                            debris_picked=sum(p["actual"] == "other" for p in sim.picks),
                            lost=sum(i.state == "lost" for i in sim.items))}
