# A request, from the Phase 5 ground-release boundary, that Commander install its landing
# auto-disarm suppression for this flight.
#
# The boundary is the last point in a launch where Commander is still the authority on whether this
# is a flight at all, so it is where the session that Commander later suppresses on gets established.
# The request is published only after the boundary has validated the landing geometry; Commander
# re-checks that geometry against its own subscription to the same topic before it answers, so
# neither side can install a release the other would have refused.
#
# One transaction per attempt. The mode manager re-publishes while it waits for the answer, and a
# repeat carries the *same* `transaction_id` so that it re-affirms the installation rather than
# restarting it; a new attempt, or a new flight, is a different id. The id is derived from the
# flight's identity, so two sides that disagree about which flight this is also disagree about which
# transaction they are in.
#
# `attempt` is published beside the id because the id alone carries no order. A receiver that already
# holds an installation cannot tell a current request from an older one replayed off a latest-value
# topic, and the approved contract requires it to reject the older one rather than absorb it into the
# binding its landing approval is matched against. The counter comes from the requester -- it is the
# only side that knows how many attempts it has made -- and the transaction is checked against it, so
# an id and a counter that disagree are refused rather than reconciled.
#
# Nothing here is a command to the vehicle. The request carries no setpoint, no throttle and no
# target; it describes what the boundary has already decided and asks Commander to match it. In
# particular it does *not* carry a claim about the landing geometry -- that is read by Commander
# directly, because a request that vouched for its own evidence would be evidence of nothing.
#
# `PROTOCOL_VERSION` is the version of the *contract*, not of this message's field list, so it moves
# when either side of the exchange changes meaning. Version 3 added the arm-cycle stamp to the answer;
# this message gained no field and still has to say 3, because a request is only answerable by a build
# that answers it the way this one expects to be answered.

uint64 timestamp # [us] PX4 hrt publication time
uint8 PROTOCOL_VERSION = 3
uint8 protocol_version

# The transaction this request belongs to. Zero is not a transaction and is refused: a request that
# cannot be matched to an answer is a request nobody can act on.
uint64 transaction_id

# Which attempt at this release the transaction above was derived from. Zero is the first attempt and
# is a legitimate value; a request whose `transaction_id` is not what this counter derives is refused.
uint32 attempt

# The flight. Both fields are needed -- the armed session id is a per-process counter that restarts
# at one on every boot, so on its own it names a flight on *some* boot rather than this one.
uint64 px4_boot_nonce
uint64 armed_session_id
