Hardware Setup

• Components: Small active piezo buzzers (approx. ₹20 each / ₹100 for 5). I will buy extras for spares and testing (one is already on hand for preliminary tests).
• Layout: 2 or 3 buzzers—one on each side (left/right) for directional cues, with an optional center/front buzzer.
• Wiring & Control: Connected directly to the digital GPIO pins on the Vicharak Shrike-Lite. Since active buzzers have a built-in oscillator, they only need simple HIGH/LOW digital signals and draw very little current.

Audio Alert Patterns

• Obstacle detected (side): Single short beep on the corresponding side buzzer.
• Turn cue (direction): Double beep on the side the user needs to turn toward.
• Obstacle close (urgent): Triple rapid beep on the affected side.
• Stop: Continuous tone across all buzzers simultaneously.
