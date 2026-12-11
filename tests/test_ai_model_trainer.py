import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location("trainer", Path(__file__).parents[1] / "scripts/train_ai_model.py")
trainer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trainer)


class TrainerTests(unittest.TestCase):
    def test_train_uses_only_normal_fix_rows_and_gnss_features(self):
        with tempfile.NamedTemporaryFile("w", newline="", encoding="utf-8", delete=False) as f:
            fields = ["fix", "hdop", "sat_used", "gsv_snr_avg", "accel_magnitude",
                      "gyro_magnitude", "sat_visible", "anomaly"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for i in range(40):
                writer.writerow(dict(fix=1, hdop=1.1 + i*.001, sat_used=8,
                                     gsv_snr_avg=35+i*.01, accel_magnitude=9.8,
                                     gyro_magnitude=.2, sat_visible=10, anomaly=0))
            # No-fix rows and anomalous fix rows must never contaminate the profile.
            for _ in range(50):
                writer.writerow(dict(fix=0, hdop=99.99, sat_used=0, gsv_snr_avg=8,
                                     accel_magnitude=10.7, gyro_magnitude=0.2,
                                     sat_visible=12, anomaly=0))
            for _ in range(10):
                writer.writerow(dict(fix=1, hdop=50, sat_used=1, gsv_snr_avg=5,
                                     accel_magnitude=10.7, gyro_magnitude=3.5,
                                     sat_visible=2, anomaly=1))
            path = f.name
        try:
            rows, centers, scales, mask = trainer.train(path)
            self.assertEqual(rows, 40)
            self.assertEqual(mask, 39)  # HDOP, used, C/N0, visible; no IMU
            self.assertEqual(centers[3:5], [0, 0])
            self.assertIn("trainingSamples = 40", trainer.render(rows, centers, scales, mask))
        finally:
            Path(path).unlink()

    def test_reference_coordinates_filter_training_rows(self):
        with tempfile.NamedTemporaryFile("w", newline="", encoding="utf-8", delete=False) as f:
            fields = ["fix", "lat", "lon", "hdop", "sat_used", "gsv_snr_avg", "sat_visible", "anomaly"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for _ in range(35):
                writer.writerow(dict(fix=1, lat=60.0, lon=30.0, hdop=0.8, sat_used=10,
                                     gsv_snr_avg=35, sat_visible=18, anomaly=0))
            for _ in range(40):
                writer.writerow(dict(fix=1, lat=60.01, lon=30.01, hdop=9, sat_used=2,
                                     gsv_snr_avg=8, sat_visible=3, anomaly=0))
            path = f.name
        try:
            rows, centers, scales, mask = trainer.train(path, (60.0, 30.0), 50)
            self.assertEqual(rows, 35)
            self.assertLess(centers[0], 1.0)
        finally:
            Path(path).unlink()


    def test_spoofing_signature_uses_labelled_fix_rows_and_ignores_no_fix(self):
        with tempfile.NamedTemporaryFile("w", newline="", encoding="utf-8", delete=False) as f:
            fields = ["fix", "hdop", "sat_used", "gsv_snr_avg", "sat_visible", "anomaly"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for i in range(50):
                writer.writerow(dict(fix=1, hdop=0.84, sat_used=11,
                                     gsv_snr_avg=46.0 + (i % 5) * 0.1,
                                     sat_visible=12, anomaly=1))
            for _ in range(56):
                writer.writerow(dict(fix=0, hdop=99.99, sat_used=0,
                                     gsv_snr_avg=24, sat_visible=13, anomaly=1))
            path = f.name
        try:
            rows, centers, scales, mask = trainer.train(path, role="spoofing_signature")
            self.assertEqual(rows, 50)
            self.assertEqual(mask, 39)
            self.assertEqual(centers[0], 0.84)
            self.assertEqual(centers[1], 11)
            self.assertIn("namespace GnssSpoofingSignature", trainer.render(
                rows, centers, scales, mask, role="spoofing_signature"))
        finally:
            Path(path).unlink()

    def test_too_few_normal_fix_rows_rejected(self):
        with tempfile.NamedTemporaryFile("w", newline="", encoding="utf-8", delete=False) as f:
            fields = ["fix", "hdop", "sat_used", "gsv_snr_avg", "sat_visible", "anomaly"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for _ in range(40):
                writer.writerow(dict(fix=0, hdop=99.99, sat_used=0,
                                     gsv_snr_avg=30, sat_visible=10, anomaly=0))
            path = f.name
        try:
            with self.assertRaises(ValueError):
                trainer.train(path)
        finally:
            Path(path).unlink()


if __name__ == "__main__":
    unittest.main()
