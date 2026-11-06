#!/usr/bin/env python3
"""R5.11：两臂计划表的结构单测（只校验表本身，不起 ROS）。"""
import csv
import os
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PLAN_DIR = os.path.join(HERE, "..", "src", "chapter10_tutorials", "scripts", "plans")


def load_plan(name):
    path = os.path.join(PLAN_DIR, name)
    with open(path, encoding="utf-8") as fh:
        return [row for row in csv.DictReader(fh)]


def domain_list_of(row):
    return [row[k] for k in ("d1", "d2", "d3", "d4") if row.get(k)]


class PlanCsvTests(unittest.TestCase):
    def test_continuous_plan_lengths_are_2_4_6_8(self):
        rows = load_plan("r511_continuous.csv")
        self.assertEqual(len(rows), 2)
        for r in rows:
            self.assertEqual(domain_list_of(r), ["2", "4", "6", "8"])
            self.assertEqual(r["domain_duration"], "600")

    def test_cell_plan_covers_five_lengths_and_two_hs(self):
        rows = load_plan("r511_cells.csv")
        self.assertEqual(len(rows), 10)
        self.assertEqual(sorted({int(domain_list_of(r)[0]) for r in rows}),
                         [2, 4, 6, 8, 10])
        self.assertEqual(sorted({r["hs"] for r in rows}), ["0.5", "4.0"])

    def test_clock_tiers_follow_point_budget(self):
        rows = load_plan("r511_cells.csv")
        by_len = {int(domain_list_of(r)[0]): r["clock"] for r in rows}
        self.assertEqual(by_len[2], "3")
        self.assertEqual(by_len[6], "3")
        self.assertEqual(by_len[8], "1")
        self.assertEqual(by_len[10], "1")


if __name__ == "__main__":
    unittest.main()
