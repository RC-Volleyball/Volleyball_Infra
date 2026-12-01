SELECT
  name,
  COALESCE(idx, -1) AS idx,
  severity,
  source,
  value
FROM stats
WHERE value != 0
  AND (
    severity IN ('error', 'data_loss')
    OR name LIKE '%overwritten%'
    OR name LIKE '%discarded%'
    OR name LIKE '%dropped%'
    OR name LIKE '%loss%'
  )
ORDER BY name ASC, idx ASC;
