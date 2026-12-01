SELECT
  clock_id,
  clock_name,
  COUNT(*) AS samples
FROM clock_snapshot
GROUP BY clock_id, clock_name
ORDER BY clock_id ASC;
