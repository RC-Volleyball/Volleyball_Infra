WITH flow_hops AS (
  SELECT
    COALESCE(
      CAST(EXTRACT_ARG(s_out.arg_set_id, 'debug.trace_id') AS INTEGER),
      CAST(EXTRACT_ARG(s_out.arg_set_id, 'args.trace_id') AS INTEGER),
      CAST(EXTRACT_ARG(s_in.arg_set_id, 'debug.trace_id') AS INTEGER),
      CAST(EXTRACT_ARG(s_in.arg_set_id, 'args.trace_id') AS INTEGER),
      f.trace_id
    ) AS trace_id,
    f.trace_id AS internal_flow_id,
    s_out.name AS out_name,
    s_out.ts AS out_ts,
    p_out.pid AS out_pid,
    s_in.name AS in_name,
    s_in.ts AS in_ts,
    MAX(0, s_in.dur) AS in_dur,
    p_in.pid AS in_pid
  FROM flow f
  JOIN slice s_out ON f.slice_out = s_out.id
  JOIN slice s_in ON f.slice_in = s_in.id
  LEFT JOIN thread_track tt_out ON s_out.track_id = tt_out.id
  LEFT JOIN thread t_out ON tt_out.utid = t_out.id
  LEFT JOIN process p_out ON t_out.upid = p_out.id
  LEFT JOIN thread_track tt_in ON s_in.track_id = tt_in.id
  LEFT JOIN thread t_in ON tt_in.utid = t_in.id
  LEFT JOIN process p_in ON t_in.upid = p_in.id
)
SELECT
  trace_id,
  MIN(out_ts) AS start_ts_ns,
  MAX(in_ts + in_dur) AS end_ts_ns,
  ROUND((MAX(in_ts) - MIN(out_ts)) / 1000.0, 3) AS dispatch_us,
  ROUND((MAX(in_ts + in_dur) - MIN(out_ts)) / 1000.0, 3) AS e2e_us,
  COUNT(*) AS hops,
  MIN(out_pid) AS src_pid,
  MAX(in_pid) AS dst_pid,
  MAX(
    CASE
      WHEN out_pid IS NOT NULL AND in_pid IS NOT NULL AND out_pid != in_pid THEN 1
      ELSE 0
    END
  ) AS cross_process
FROM flow_hops
GROUP BY internal_flow_id, trace_id
ORDER BY start_ts_ns ASC, trace_id ASC;
