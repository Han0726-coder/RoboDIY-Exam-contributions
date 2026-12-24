# Align four eyes and insert the pin

## 1. Scenario
A worker secures four sliding parts in a service fixture with a through pin.

## 2. Goal sentence
Line up the four colored eyes and pass the pin through them and both fixed guides.

## 3. Design intent
The slides lose height under gravity. Four vertical prismatic joints under `/World/Cell/Slides/`
provide travel limits without motors, springs or latches. Each slide has its own lower stop and
can travel 6 mm above the fixed guide height. The loose pin has a round shaft and a flat-bottomed
head. Each guide and eye has a through bore made of twelve convex wall sections.

## 4. Stock gripper comparison
The four foot centers span 117 to 126 mm, wider than the stock jaw opening. The partitions separate
the feet. In the public stock-gripper control, the orange and violet eyes each rose more than
28 mm in the recorded observations, while the lime eye rose less than 1 mm. The four eyes
never reached the required alignment together and the pin did not pass through.

## 5. Tool structure
At the guide height the four feet are at different levels. The assembly must remain accessible to
the moving pin. The judge accepts any approach that satisfies the recorded physical conditions.

## 6. Reference solution
Both public reference trials passed with one print each. The pin remained through all six bores
after release for the full final second.

## 7. Success predicates
All parts must remain dynamic under gravity with only the four declared slides. Each eye center
must be within 2.5 mm of the guide height from one 30 Hz sample before the tip center crosses the
first moving eye's near face through full insertion. A fresh crossing can start another attempt.
Full insertion requires a tip at least 5 mm past the far guide, the shaft start no farther in than
0.5 mm past the entry guide, and a centerline inside the six bores on both faces with clearance
of the pin radius less a 0.5 mm allowance. Withdrawing behind the last eye's far face requires
another insertion. During the last second the pin must remain through all six bores, and no part
may be attached or in contact with the robot or tool above 0.005 N. All five bodies must remain
at or below 5 mm/s and 0.08 rad/s.

## 8. Stages
Eyes level, pin entered, pin through, done. The last stage includes the entire released hold.

## 9. What varies between seeds
The fixture shifts, and the guide height, pitch, foot offsets, initial heights and shaft dimensions
vary. The masses of the individual slides vary independently and remain hidden.

## 10. Assets and licences
The bench, lighting and warehouse adapt [Yunbei Zhang's pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard)
from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The fixture, slides,
pin and scoring are new. The environment uses the platform image's bundled assets.
