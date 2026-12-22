# Dual-Cluster MoE Hardware Scheduler

The scheduler assigns expert workloads to compute clusters C2 and C3 based on
each expert's token count and the resources available on each cluster.

## Input window

`moe_scheduler_reg_wrapper` receives expert descriptors through the register
interface. It stores nine hot and five cold descriptors. Each round considers
the first five hot descriptors and the first cold descriptor. The remaining
entries refill the window as the scheduler assigns work.

## Scheduling core

`moe_scheduler_core` tracks both cluster timelines and the remaining workload.
The scheduling mode determines which of 28 configurations
`sched_distilled_round_engine` evaluates. The engine reuses the same circuits
to search for start times, check bandwidth, and score candidates. The core
updates both cluster timelines using the selected schedule.

## Task output

Each cluster can hold one pending task until its prefetch target is known.
Tasks then enter a shared eight-entry FIFO. At the head of the FIFO,
`sched_task_word_pack` combines the task descriptor, slot ID, and prefetch
descriptor into a 64-bit word for readout through the register interface.
