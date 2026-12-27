# Align four eyes and insert the pin

## 1. Scenario
A worker retrieves a loose pin from a deep storage channel and secures four sliding parts
in an enclosed service fixture. The channel and the feed shelf each have gaps under the head and shaft.

## 2. Goal sentence
Line up the four colored eyes and pass the pin through them and both fixed guides.

## 3. Design intent
Four prismatic joints under `/World/Cell/Slides/` constrain the eyes to vertical travel.
Two low slides return under gravity. Two high slides have passive linear spring drives with a
fixed rest point beyond the upper stop. No target changes during the episode. Each slide can
travel 6 mm past alignment. These opposing loads must be carried together during threading. The loose pin has a round shaft and a flat-bottomed
head. Each guide and eye has a through bore made of twelve convex wall sections.

## 4. Stock gripper comparison
The pin head sits below the channel walls. The four slide tabs span more than the stock
jaw opening. A housing surrounds the slides. Each service port is laterally offset from
the tab behind it. The opposite wall has barred sight slots. A stock finger moving straight through the opening misses the tab.

On the public scene, neither the stock gripper nor the printed control aligned all four eyes. Neither inserted the pin through all six bores.

## 5. Tool structure
A tool that moves a slide must reach a bearing surface inside the housing. Opposing return
forces and differing tab heights require support at different levels while the pin passes.
The tabs, the openings and the clearance for the shaft all affect the fit. The storage channel
and the empty shelf both have gaps under the pin. Any physically successful method counts.

## 6. Reference solution

The reference passed both public-scene trials. The reference program and control designs are private.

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
The fixture shifts, and the guide height, pitch, tab offsets, initial heights and shaft dimensions
vary. The service openings follow the slides and the travel of their tabs. The two patterns of alternating high and low eyes can swap. The storage channel shifts, the bearing height changes, and the spacing between its two
gaps varies with the feed shelf. The masses of the individual slides vary independently and remain hidden.

## 10. Assets and licences
The bench, lighting and warehouse adapt [Yunbei Zhang's pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard)
from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The fixture, slides,
pin and scoring are new. The environment uses the platform image's bundled assets.
