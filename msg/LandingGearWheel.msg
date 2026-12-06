uint64 timestamp # time since system start (microseconds)

float32 normalized_wheel_setpoint	# negative is turning left, positive turning right [-1, 1]

# ---------------------------------------------------------------------------------------------
# The wheel consumer's report back to whoever reserved the wheel.
#
# Appended, and neutral on every frame the wheel consumer does not produce a report for: a purpose
# of zero, a zero token and zero identity. The mixer, the logger and every existing reader take the
# two fields above and are unaffected -- these carry no setpoint and actuate nothing.
#
# Why here rather than on a topic of its own: this is the one frame the wheel consumer is known to
# publish, and it is already the frame the reservation side watches to learn that a controller has
# read what it was handed. A separate topic would be a second, independently scheduled statement
# about the same read, and the two could disagree about which cycle they describe.
# ---------------------------------------------------------------------------------------------

uint8 WHEEL_CONSUMER_PURPOSE_LEGACY = 0
uint8 WHEEL_CONSUMER_PURPOSE_PHASE5_VISION = 1
uint8 WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP = 2
uint8 WHEEL_CONSUMER_PURPOSE_PHASE5_LINE = 3

uint8 WHEEL_CONSUMER_RESULT_NONE = 0
uint8 WHEEL_CONSUMER_RESULT_NOT_OWED = 1
uint8 WHEEL_CONSUMER_RESULT_COMPLETED = 2

# What the cycle this frame reports on was for.
uint8 wheel_consumer_purpose

# The binding the report is made under. All of it is filled in by the consumer from the facility's
# own records, never from a value it was handed, so a report attributable to a live registered object
# is distinguishable from one attributable to whatever a producer believed.
uint64 wheel_consumer_owner_token
uint64 wheel_consumer_process_id
uint32 wheel_consumer_instance
uint8 wheel_consumer_owner

# What the consumer did with the wheel it used to own, or zero when there was nothing to report.
uint8 wheel_consumer_result
