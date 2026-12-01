SELECT
  s.name AS name,
  COUNT(*) AS count,
  ROUND(MIN(s.dur) / 1000.0, 3) AS min_us,
  ROUND(AVG(s.dur) / 1000.0, 3) AS avg_us,
  ROUND(PERCENTILE(s.dur, 50) / 1000.0, 3) AS p50_us,
  ROUND(PERCENTILE(s.dur, 95) / 1000.0, 3) AS p95_us,
  ROUND(PERCENTILE(s.dur, 99) / 1000.0, 3) AS p99_us,
  ROUND(MAX(s.dur) / 1000.0, 3) AS max_us
FROM slice s
WHERE s.dur >= 0
  AND s.name IS NOT NULL
GROUP BY s.name
ORDER BY avg_us DESC, count DESC, s.name ASC;
