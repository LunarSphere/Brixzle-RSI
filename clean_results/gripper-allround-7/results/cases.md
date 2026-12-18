# Selected stack cases

Simulated, uncalibrated contact. All distances in mm. The gap is a lower bound on airframe clearance sampled at simulation steps. Rise is carrier travel during the short pull. Retreat is the empty withdrawal after the pull rejects a pickup. A negative bound alone cannot prove a strike.

|Study|ID|X error|Y error|Rise|Retreat|Gap|Forbidden contact|Outcome|
|---|---:|---:|---:|---:|---:|---:|---|---|
|[unguarded](unguarded/rows.jsonl.gz)|21|9.77|10.05|0.51|—|-105.29|yes|forbidden contact|
|[repeat](repeat/rows.jsonl.gz)|21|9.77|10.05|0.51|98.80|18.23|no|proof rejection|
|[confirm](confirm/rows.jsonl.gz)|14|3.43|14.17|1.74|—|18.43|no|failed engagement|
|[confirm](confirm/rows.jsonl.gz)|18|7.69|9.56|2.79|—|17.78|no|failed engagement|
|[confirm](confirm/rows.jsonl.gz)|27|1.17|-15.58|0.19|0.34|18.73|no|failed retreat|
|[confirm](confirm/rows.jsonl.gz)|36|7.63|-6.99|3.21|—|18.86|no|unseated before unload|
|[confirm](confirm/rows.jsonl.gz)|52|-10.68|-11.42|2.65|—|16.21|no|pass|
|[confirm](confirm/rows.jsonl.gz)|54|-9.33|-11.53|3.14|—|12.37|no|pass|
|[confirm](confirm/rows.jsonl.gz)|64|10.64|-1.14|3.26|—|19.46|no|unseated before unload|
|[confirm](confirm/rows.jsonl.gz)|80|-13.27|-8.92|12.35|113.69|17.28|no|proof rejection|
