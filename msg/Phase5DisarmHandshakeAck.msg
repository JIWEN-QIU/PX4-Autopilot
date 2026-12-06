# Commander's answer to a `Phase5DisarmHandshakeRequest`, on the same transaction.
#
# The boundary may only take the ground release once it holds an acceptance that is current, in
# protocol, about this flight, and for the transaction it asked under. Anything short of that keeps
# the release closed -- there is no timeout that opens it, because what is being waited for is a
# takeoff and what would be assumed is a permission Commander never gave.
#
# A refusal is published rather than left as silence, and it carries its own reason, so that a
# takeoff held at the boundary is reportable to the operator instead of looking like a hang. The
# refusal is also the only thing that distinguishes "Commander said no" from "Commander is not
# running", which are the same empty topic and two different problems.
#
# `armed_generation` is Commander's own count of arm cycles, stamped on the answer because the
# requester cannot know it before it asks.
#
# `armed_since_us` is the cycle itself rather than its number: the stamp Commander armed on, echoed
# so that both sides can name the same moment. The requester binds the installation to it, and it is
# the field that makes the binding checkable, because the generation above it is not -- a requester
# has no source for Commander's count except this answer, so holding an installation against it would
# compare the answer with itself. The arm stamp is published independently, on `vehicle_status`, by
# the same side that writes this answer, so a requester reads it for itself and the two have to
# agree. A disarm ends an arm cycle without changing any other field on this topic, which is exactly
# the case the generation could not see.

uint64 timestamp # [us] PX4 hrt publication time
uint8 PROTOCOL_VERSION = 3
uint8 protocol_version

# The transaction being answered, echoed so that a boundary re-reading a latest-value topic can tell
# its own answer from the one left behind by the attempt before it.
uint64 transaction_id

# The flight the answer is about, echoed from the request and matched against Commander's own view
# rather than taken on trust.
uint64 px4_boot_nonce
uint64 armed_session_id

# Commander's arm-cycle count at the moment of the answer. Zero means Commander has no generation to
# bind to, which is a refusal however the `accepted` flag reads.
uint64 armed_generation

# The moment that cycle began, on the same clock as `timestamp`: Commander's `vehicle_status.armed_time`
# as of the answer, and the same value the boundary reads for itself off that topic. Zero means the
# answer cannot say which arm cycle it was granted in, which is a refusal however the rest reads -- an
# acceptance nothing can place in time is an acceptance nothing can hold a flight against.
uint64 armed_since_us

# Whether the release may be installed, and when it may not, why not. The reason is meaningful only
# while `accepted` is false; an acceptance carries `REFUSAL_NONE`.
bool accepted
uint8 REFUSAL_NONE = 0
uint8 REFUSAL_NOT_RECEIVED = 1
uint8 REFUSAL_PROTOCOL = 2
uint8 REFUSAL_NO_TRANSACTION = 3
uint8 REFUSAL_NO_IDENTITY = 4
uint8 REFUSAL_TIME = 5
uint8 REFUSAL_NOT_ARMED = 6
uint8 REFUSAL_GEOMETRY = 7
uint8 REFUSAL_GEOMETRY_STALE = 8

# The request was admissible and the acceptance it asks for had not been committed when the answer was
# written. Its own value rather than "not admitted", because the two are different facts about
# different sides: the four values above are Commander judging the request, and this is Commander's own
# record not having moved yet -- a rearm, a reboot or a disarm cleared the session in the same cycle the
# request arrived, and `evaluate` spends that cycle reporting the clear rather than opening the session
# it replaces. The answer is therefore computed from the *committed* record and never from the request,
# so it can never claim an installation Commander did not make. The boundary re-asks every cycle it
# waits, so a deferral costs one cycle and is not a rejection.
uint8 REFUSAL_DEFERRED = 9

# The request is older than the arm cycle it is being judged in. A request written before the last arm
# edge is a request about the flight before it, and it is the one replay the armed-session id and the
# geometry cannot catch: both can still be the ones the ended flight left behind, so the moment this
# side armed is the only fact that says the flight the request was written for is over.
uint8 REFUSAL_BEFORE_ARM = 10

# The request is well formed and admissible, and the transaction on it does not derive from the attempt
# counter it carries -- or it derives from an attempt at or before the one already installed.
#
# The transaction id is a one-way function of the flight's identity and the attempt number, so a
# receiver holding an installation cannot recover the attempt from the id and cannot order two ids
# against each other. Without the requester's own counter, an earlier attempt replayed off a
# latest-value topic and the current attempt are the same message, and whichever arrived last would win:
# the binding would move backwards onto a release Commander had already superseded. So the counter
# travels with the request and the pair has to agree, and the answer is settled by the requester's
# attempt order rather than by this side's delivery order.
#
# A requester that restarts is answered this refusal, because its counter restarts with it and cannot be
# shown to be later than what is installed. That is deliberate and there is no resynchronisation in the
# protocol: the operator ends the situation the way it began, by the arm cycle, which clears the record
# and lets the next attempt be admitted as a first one.
uint8 REFUSAL_TRANSACTION_ORDER = 11

uint8 refusal
