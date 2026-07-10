# rmc_local_mapping

Header-only definitions of the floating point cost values used in local cost
maps: `NO_INFORMATION` (NaN), `LETHAL_OBSTACLE` and
`INSCRIBED_INFLATED_OBSTACLE` (infinity), together with the predicates to test
a cost value against them.

Like a message definition, this header is the contract between the producers
of local cost maps (the local mapping side, publishing
`local_costmap`) and their consumers (the palp trajectory
planner). It is a vendored subset of the DLR-internal `rmc_local_mapping`
package, kept under its original name and namespace.
