"""Interference checks between parts of the layout model."""
import functools
import numpy as np
import rcache as RC          # rev. 0.18d: content-addressed results (tools/rcache.py)
from manifold3d import Manifold

# designed contacts: (substring a, substring b)
ALLOW = [
    # rev. 0.24: what holds the ends of the clock springs (parts.clock_hooks, carriage_motor); the front barrel turns with its
    # pins in the model's states, the spring stands
    ('wall hook pin', 'barrel'), ('wall hook pin', 'mainspring'), ('arbor hub', 'arbor'), ('arbor hub', 'mainspring'),
    ('carriage motor arbor pin', 'carriage motor arbor'), ('carriage motor arbor pin', 'carriage drive spring'),
    ('carriage motor wall pin', 'carriage motor barrel'), ('carriage motor wall pin', 'carriage drive spring'),
    # rev. 0.16: the font ring on the shuttle's spokes (dowels pressed in the spokes, knurled screws into inserts), the
    # blocks, combs and pins in the ring; the reading arm on the post's pin and dowel, its nut on the pin
    ('font ring dowels', 'shuttle'), ('font ring dowels', 'font ring'), ('font ring screws', 'font ring inserts'), ('font ring screws', 'font ring'),
    ('font ring inserts', 'shuttle'), ('font ring screws', 'shuttle'), ('type block', 'font ring'), ('code comb', 'font ring'), ('comb pin', 'font ring'),
    ('reading arm pin', 'reading post'), ('reading arm dowel', 'reading post'), ('reading arm rest', 'reading post'), ('reading arm pin', 'reading stem and arm'),
    ('reading arm dowel', 'reading stem and arm'), ('reading arm nut', 'reading arm pin'), ('reading arm nut', 'reading stem and arm'),
    ('ribbon spindle', 'ribbon post'), ('ribbon spindle', 'ribbon spool'),     # rev. 0.15
    # rev. 0.19: the rear barrel, the chain between the arbors, the crank's pair: what is pressed or meshes
    ('chain wheel pin', 'arbor'), ('chain wheel', 'winding chain'), ('barrel arbor clip', 'arbor'), ('winding crank clip', 'winding crank axle'), ('winding click pin', 'rear cheek right'),
    # rev. 0.15: the H block -- axle in the bracket and the sleeve, slides on their guides and the rollers, the carrier on
    # its rod with the finger in its slot and the springs, the pawl on its axle; the rocker
    # on its drum (friction) and the roller's shaft; the wires' clips and blocks on what carries them
    ('H axle', 'H bracket'), ('H axle', 'H sleeve'), ('H slide', 'H sleeve'), ('H slide', 'guides'),
    ('H bracket', 'guides'), ('H bracket', 'H cable end'), ('H bracket', 'base plate'),
    ('H pawl', 'H pawl axle'), ('H pawl lifter', 'H pawl axle'), ('H pawl', 'H pawl lifter'), ('H pawl axle', 'H bracket'), ('H pawl', 'H sleeve'),
    ('H carrier', 'H carrier rod'), ('H carrier rod', 'H bracket'), ('H finger', 'H carrier'), ('H carrier spring', 'H carrier'),
    ('H carrier spring', 'H bracket'), ('H cable end', 'H bracket'), ('H finger', 'H sleeve'), ('H finger', 'H bracket'),
    ('feed roller shaft end', 'feed roller'), ('feed roller shaft end', 'carriage end plate'), ('shift detent wheel', 'feed roller shaft end'),
    ('shift rocker', 'shift detent wheel'), ('shift detent spring', 'shift rocker'), ('shift detent spring', 'shift detent wheel'),
    ('feed roller shaft end', 'roller knob'), ('feed roller shaft right', 'roller knob'), ('feed roller shaft right', 'carriage end plate'),
    ('feed roller shaft right', 'feed roller'), ('feed roller shaft end', 'line space ratchet'), ('feed roller shaft end', 'line space pinion'),
    ('line space pawl pin', 'line space pinion'), ('line space pawl pin', 'line space pawl'), ('return lever pivot', 'return lever'),
    ('return lever pivot', 'line space guide'), ('line space rack', 'return lever'),
    ('paper deflector', 'carriage end plate'),     # rev. 0.16d: its ends in the slots of the cheeks printed with the end plates
    ('line space rack', 'line space guide'), ('shift cable bracket', 'carriage end plate'), ('shift cable end', 'shift cable bracket'),
    ('shift rocker spring', 'shift rocker'), ('shift rocker spring', 'shift cable end'), ('shift rocker spring', 'shift cable bracket'),
    ('O wire clip', 'W follower axis'), ('N wire eyelet', 'stop selector lever'), ('N wire housing block', 'motor cheek'),
    ('cycle trip lever pin', 'cycle trip lever'), ('cycle trip lever pin', 'cycle trip link'), ('cycle trip pin', 'cycle trip lever'), ('cycle trip pin', 'cycle trip post'), ('cycle stop latch hook pin', 'cycle stop latch'),
    ('cycle stop latch hook pin', 'cycle trip link'), ('lock spring', 'lock link'), ('lock spring', 'W latch wire post'), ('lock link', 'cycle stop arm'),
    ('tier shaft', 'tier crank'), ('tier shaft', 'tier arm'), ('tier crank pin', 'tier crank'), ('tier arm pin', 'tier arm'), ('tier crank key', 'tier crank'), ('tier crank key', 'tier shaft'),
    ('tier arm key', 'tier arm'), ('tier arm key', 'tier shaft'), ('tier shaft clip', 'tier shaft'), ('tier spring', 'tier crank'), ('tier spring', 'key return bar post'), ('idle shaft', 'idle crank'), ('idle crank key', 'idle crank'),
    ('idle crank key', 'idle shaft'), ('idle shaft clip', 'idle shaft'), ('idle wire arms', 'idle shaft'), ('idle wire arms key', 'idle wire arms'), ('idle wire arms key', 'idle shaft'),
    ('lock wire anchor', 'idle wire arms'), ('lock key sheath stop', 'idle wire block'), ('lock wire anchor', 'lock key sheath stop'), ('read lock wire end', 'read lock lever'), ('read lock wire end', 'read lock sheath stop'),
    ('read lock sheath stop', 'read rocker bracket'), ('hammer lock wire end', 'hammer lock lever'), ('hammer lock wire end', 'hammer lock sheath stop'), ('hammer lock sheath stop', 'hammer lock guide'),
    ('reset dog pin', 'memory pawl lifter'), ('reset dog pin', 'reset dog'), ('reset wire nipple', 'wire cord reset'), ('H reset nipple', 'wire cord H reset'), ('H reset nipple', 'H pawl lifter'), ('reset wire nipple', 'memory pawl lifter'), ('wire cord H reset', 'H pawl lifter'), ('wire cord H reset', 'reset wire noodle'), ('reset sheath stop', 'sector bracket'), ('reset sheath stop', 'wire cord'), ('sleeve R spring', 'memory trip hub'),
    # rev. 0.14 stage 2b: the governor's brake -- collars on the arbor (fixed pinned, sliding), the felt on the plate,
    # the leaf springs in the collars and the weights on the springs, the arbor's end in the plate
    ('governor sliding collar', 'governor arbor'), ('governor fixed collar', 'governor arbor'), ('governor brake pad', 'governor brake plate'),
    ('governor leaf spring', 'governor sliding collar'), ('governor leaf spring', 'governor fixed collar'), ('governor weight', 'governor leaf spring'),
    ('governor brake plate', 'governor arbor'), ('governor brake plate', 'base plate'),
    # rev. 0.14b: key return springs under the levers, their bar and posts; the stem's collar under the comb (rest stop)
    # rev. 0.16b: the stems in their caps' sockets; the pins across the laps of the levers printed in two pieces
    ('cap ', 'stem '), ('lever lap pin', 'lever '),
    ('key return spring', 'lever '), ('key return spring', 'key return bar'), ('key return bar post', 'key return bar'),
    ('key return bar post', 'base plate'),
    # rev. 0.14 (physics checks): the clips on the lever pivot rod (in their grooves, against the brackets)
    # rev. 0.14: supports of stage 1
    ('stop selector lever', 'stop selector spring'), ('motor cheek 175', 'stop selector spring'), ('H finger', 'H finger spring'), ('cycle trip post', 'cycle trip spring'), ('cycle trip link', 'cycle trip spring'),      # rev. 0.27
    ('cycle trip post', 'base plate'), ('cycle trip pin', 'cycle trip post'), ('cycle trip pin', 'cycle trip lever'), ('cycle trip post', 'cycle trip lever'),
    ('cycle stop latch post', 'base plate'), ('cycle stop latch pin', 'cycle stop latch'), ('cycle stop latch pin', 'cycle stop latch post'),
    ('zero stop M bridge', 'escapement bracket'), ('zero stop M bridge', 'memory zero stop'), ('pusher guide hanger', 'selector comb'), ('pusher guide hanger', 'pusher guide'),
    ('stop carrier rod clip', 'stop carrier rod'), ('stop carrier rod clip', 'stop carrier rod bracket'), ('read lock axle clip', 'read lock axle'),
    ('paper guide cheek', 'carriage end plate'), ('paper guide cheek', 'paper guide'), ('paper rest arm', 'carriage end plate'), ('paper rest arm', 'paper rest'),
    ('return rocker post', 'base plate'), ('row detent wedge spring', 'row detent wedge'), ('row detent wedge spring', 'row detent wedge lug'),
    ('row detent wedge lug', 'row detent post'), ('governor flywheel', 'governor arbor'),
    # rev. 0.14: return rockers -- the rod's pin in the slot, the roller on the return cam, the rocker on its pin and post
    ('return rocker', 'cam rod'), ('return rocker', 'return rocker pin'), ('return rocker pin', 'return rocker post'),
    ('return rocker', 'return rod'), ('return rod', 'return rocker post'), ('return rod rotate', 'cam rotate return'), ('return rod lift', 'cam lift return'),
    ('rotate tape return', 'pulley and detent'), ('rotate tape return', 'rotate tape idler'), ('rotate tape return', 'rotate tape tensioner'),
    ('rotate tape idler', 'rotate tape idler post'), ('rotate tape idler post', 'U-frame base'), ('rotate tape tensioner', 'tape slider'),     # rev. 0.14: the keeper is screwed round the hub
    ('lever pivot clip', 'lever pivot rod'), ('lever pivot clip', 'pivot bracket'),
    # rev. 0.12: the case: its panels, inlays and pillars are bonded or screwed to each other
    ('case ', 'case '),
    # rev. 0.11: carriage release (axle in its bores, the sheath stop on the escapement's back post)
    ('carriage release axle', 'carriage release key'), ('carriage release axle', 'carriage release bracket'),
    ('dog release sheath stop', 'escapement bracket'),
    # rev. 0.11: the indicator's wire in the reading head's top, the margin abutment on the escapement bracket
    ('print point indicator', 'reading head'), ('margin abutment', 'escapement bracket'),
    # rev. 0.11: the idle cycle's locks (axles in their bores, the hammer lock's bar bonded to the post plate)
    ('read lock lever', 'read lock axle'), ('read rocker bracket', 'read lock axle'), ('hammer lock lever', 'hammer lock axle'),
    ('hammer lock guide', 'hammer lock axle'), ('hammer lock guide', 'U-frame arm and hammer post'),
    # rev. 0.10: code combs on the ring, the reading head, receivers and the read cam
    ('code comb', 'shuttle'), ('comb pin', 'shuttle'), ('comb pin', 'code comb'), ('feeler', 'reading head'),
    ('reading retract bar', 'reading head'), ('reading retract bar', 'feeler'), ('reading head', 'reading stem'),
    ('reading stem', 'reading post'), ('reading post', 'U-frame base'), ('read cable end', 'reading post'),
    ('read cord', 'read pulley'), ('read cord', 'feeler'), ('read cord', 'reading retract bar'), ('read cord', 'read sheath stop'),
    ('read pulley', 'read pulley pin'), ('read pulley pin', 'reading cord hanger'), ('read pulley pin', 'reading cord frame'),
    ('read pulley pin', 'reading head'), ('read sheath stop', 'reading stem and arm'), ('reading cord frame', 'reading stem and arm'),
    ('reading cord hanger', 'reading head'), ('reading cord hanger pin', 'reading'), ('H cable end N', 'H carrier'), ('reset wire noodle', 'H bracket'),
    ('read slide pulley', 'read slide stops'), ('H slide pulley', 'H bracket'), ('H slide cord', 'H slide'), ('H slide cord', 'H slide pulley'),
    ('H slide cord', 'H slide sheath stop'), ('H slide sheath stop', 'H bracket'), ('H slide cord', 'H bracket'), ('read slide cord', 'read slide stops'), ('read slide cord', 'read slide'), ('read slide cord', 'read slide pulley'),
    ('read slide cord', 'read slide sheath stop'), ('read slide sheath stop', 'read slide stops'),
    ('read cable end', 'U-frame base'), ('read slide', 'memory sleeve'), ('read slide', 'read slide stop'),
    ('read slide', 'guides'), ('read slide stop', 'guides'), ('cam read', 'cycle shaft'), ('read rocker', 'cam read'),
    ('read rocker', 'read rocker axle'), ('read rocker bracket', 'read rocker axle'), 
    # rev. 0.18i: the bare cords of the Bowden wires: on the lever they pull, in the stop and the housing they come from
    ('wire cord', 'sheath'), ('wire cord R', 'read rocker'), ('wire cord W', 'W latch rack'), ('wire cord W', 'W wire bracket'),
    ('wire cord release', 'carriage release key'), ('wire cord O block', 'shift drive spring'), ('wire cord O block', 'H cable end O'),
    ('wire cord S block', 'H cable end S'), ('wire cord S block', 'H carrier'), ('wire cord N block', 'H cable end N'), ('wire cord N block', 'H finger'),
    ('wire cord N block', 'H carrier'), ('wire cord S rocker', 'shift rocker'), ('wire cord S rocker', 'shift cable end'), ('wire cord O follower', 'O follower'), ('wire cord N lever', 'N wire housing block'),
    ('wire cord N lever', 'stop selector lever'), ('wire cord reset', 'reset sheath stop'), ('wire cord reset', 'memory pawl lifter'),
    ('slide return spring', 'slide return spring pin'), ('slide return spring pin', 'U-frame base'),
    ('W latch rack', 'escapement rod Y'), ('memory holding pawl spring', 'memory holding pawl'), ('detent pawl peg', 'U-frame base'), ('carriage motor pulley pin', 'carriage motor bracket'), ('carriage motor arbor clip', 'carriage motor arbor'), ('carriage motor pulley clip', 'carriage motor pulley pin'), ('carriage motor bracket', 'carriage motor ratchet'), ('carriage motor cord', 'carriage motor pulley'), ('carriage motor cord A', 'carriage motor pulley'), ('carriage motor cord A', 'carriage motor snail'), ('carriage motor cord', 'carriage end plate -1'), ('ribbon vibrator peg', 'U-frame base'), ('winding ratchet pin', 'winding gear'), ('winding click pin', 'motor cheek'), ('case deck rest', 'comb bridge'), ('sheath stop', 'escapement bracket'), ('bell stud', 'bell'), ('bell hammer', 'bell lever'), ('margin lock axle', 'escapement bracket'), ('sheath stop', 'margin lock block'), ('W latch axle', 'W wire bracket'), ('bell axle', 'bell bracket'), ('bell finger pin', 'bell'), ('sheath stop', 'W wire bracket'), ('sheath stop', 'wire post'), ('wire anchor', 'lock link'), ('W latch wire end', 'W latch pawl'), ('finger guard rod', 'escapement bracket'), ('cam sheath stop', 'esc follower bracket'), ('wire anchor', 'follower'), ('esc follower axle', 'follower'), ('escapement stop finger pin', 'escapement stop finger'), ('M coupling lever pin', 'memory lever M'), ('M coupling lever spring', 'memory lever M'), ('M coupling lever spring', 'M coupling lever'), ('M coupling fork rod', 'escapement bracket'), ('M return cord', 'memory lever M'), ('M sector stem', 'memory ratchet sector'), ('M sector stem', 'escapement bracket'), ('key sheath stop', 'back switch block'), ('back switch axle', 'rocker bracket'), ('memory lever M return spring', 'M return spring post'), ('ribbon vibrator guide pin', 'U-frame base'), ('memory holding pawl spring', 'memory lever M'), ('Y rod eye', 'escapement rod Y'), ('Y rod eye', 'base plate'), ('W latch pawl', 'W latch rack'), ('W latch pawl', 'W wire bracket'),
    ('W wire bracket', 'W follower bracket'), ('feeler', 'code comb'),
    # rev. 0.9c: escapement rebuilt -- pins pressed into the levers, ball joints, shafts in bores, the tape on the drum
    ('tail pin', 'lever '), ('rocker axle', 'rocker'), ('rocker axle', 'rocker bracket'), ('escapement tape', 'escapement stop'),
    ('escapement tape', 'escapement rod X'), ('pm-u eccentric', 'escapement bellcrank'), ('pm-u eccentric', 'pm-u detent'),
    ('escapement shaft', 'back lever B'), ('escapement shaft', 'memory lever M'), ('memory zero stop', 'escapement bracket'),
    ('back pawl', 'back lever B'), ('memory holding pawl', 'memory lever M'), ('memory coupling wedge', 'memory lever M'),
    ('memory ratchet sector', 'escapement bracket'), ('back pawl guard', 'escapement bracket'), ('escapement stop finger', 'escapement stop'),
    ('rocker bracket', 'frame'), ('rocker bracket', 'base'),
    # rev. 0.9b: pins of the reworked drives in their slots; links fixed to the parts they ride on
    ('drive bellcrank', 'cam rod'), ('drive bellcrank', 'drive bail'), ('drive bellcrank', 'drive link'), ('drive link', 'drive bail'),
    ('detent pawl', 'row detent link'), ('row detent link', 'row detent roller'), ('row detent wedge', 'row detent roller'),
    ('ribbon link', 'ribbon vibrator'), ('ribbon link', 'cam rod ribbon'), ('detent link', 'detent pawl'), ('detent link', 'cam rod detent'),
    ('lift bellcrank', 'lift output slider'), ('lift bellcrank', 'lift push rod'),
    ('stem ', 'lever '), ('selector rod', 'selector comb'), ('lift output pin', 'lift'), ('lift fork pin', 'lift fork'), ('lift fork pin', 'lift fork bracket'),
    # rev. 0.8b: stops of the print unit, O link, frame springs (pins in their bores, rods in their slots)
    ('zero stop', 'zero stop screw'), ('stop bellcrank', 'stop bellcrank pin'), ('motor cheek 175', 'stop bellcrank pin'),
    ('stop carrier', 'stop carrier rod'), ('stop carrier rod bracket', 'stop carrier rod'), ('stop selector lever', 'stop selector pin'), ('stop selector pin', 'stop selector bracket'), ('bell finger pin', 'bell finger'), ('bell finger pin', 'bell finger tab'), ('bell finger pin', 'bell lever'), ('bell finger tab', 'bell lever'), ('bell finger spring', 'bell'), ('bell axle clip', 'bell'), ('memory holding pawl stake', 'memory lever M'), ('memory holding pawl stake', 'memory holding pawl'),
    ('motor cheek 175', 'stop selector pin'), ('stop selector lever', 'motor cheek 175'), ('W follower axis', 'O follower'),
    ('O follower', 'O rod A rear'), ('O rod A rear', 'O rod A spring'), ('O rod A spring', 'O rod A front'), ('O rod A front', 'O rocker'),
    ('O rocker', 'O rocker pin'), ('lock bail guide', 'O rocker pin'), ('O rocker', 'O rod B'), ('O rod B', 'O bellcrank'),
    ('O bellcrank', 'O bellcrank pin'), ('O bellcrank bracket', 'O bellcrank pin'), ('O bellcrank', 'O post'),
    ('stop bellcrank', 'stop feeler'), ('stop bellcrank', 'stop carrier'), ('stop finger', 'stop carrier'), ('stop selector lever', 'stop finger'),
    ('stop finger', 'memory sleeve'), ('stop selector lever', 'bail N'), ('O follower', 'bail O'),
    ('frame', 'zero stop'), ('frame', 'O bellcrank bracket'), ('motor cheek 175', 'motor cheek'), ('stop carrier rod bracket', 'motor cheek'),
    ('motor cheek 175', 'motor cheek'), ('stop feeler', 'U-frame base'), ('O post', 'U-frame base'), ('slide return spring', 'zero stop'),
    ('cycle trip lever', 'cycle trip link'), ('cycle trip link', 'cycle stop latch'), ('cycle trip lever', 'bail R'), ('cycle trip lever', 'bail O'),
    ('lock bail', 'lock bail guide'), ('lock link', 'lock bail'), ('lock link', 'cycle stop latch'), ('ball race', 'lever'),
    ('row detent wedge', 'row detent post'), ('row detent link', 'row detent wedge'),
    ('row detent post', 'U-frame base'), ('row detent link', 'row detent post'), ('row detent link', 'detent link'),
    ('hammer cocking lever', 'hammer axle'), ('hammer cocking lever', 'hammer cocking rod'), ('hammer cocking rod', 'hammer trip link'),
    ('hammer spring', 'hammer axle'), ('hammer spring', 'hammer'),
    # rev. 0.14: the hammer's collar on its axle, the lip on the tab, the sear on its pin and bracket, the lug on the toe
    ('hammer collar', 'hammer axle'), ('hammer collar', 'hammer cocking lever'), ('hammer collar', 'hammer sear'),
    ('hammer sear', 'hammer sear pin'), ('hammer sear', 'hammer cocking lever'), ('hammer sear pin', 'U-frame arm and hammer post'),
    ('U-frame arm and hammer post', 'U-frame arm and hammer post'), ('hammer cocking lever', 'hammer'), ('escapement stop', 'escapement shaft'),
    ('escapement stop', 'escapement wheel'), ('hammer cocking rod', 'U-frame arm'),
    ('sector axis', 'memory sleeve'), ('memory sleeve', 'memory sleeve'), ('sector axis', 'sector bracket'), ('sector bracket', 'motor cheek'), ('sector axis', 'motor cheek'),
    ('memory pawl', 'sector bracket'), ('memory pawl', 'memory sleeve'), ('memory pawl', 'memory pawl'),
    # rev. 0.16b (order of assembly): parts made separate so that the machine can be put together
    ('memory pawl', 'memory sector'), ('stop finger', 'memory sector'), ('memory sector', 'memory sleeve'), ('memory trip hub', 'memory sleeve'),
    ('memory trip hub', 'memory sector'), ('memory trip hub', 'sector bracket'), ('memory pawl lifter', 'memory trip hub'), ('sector axis', 'memory trip hub'),
    ('memory sector', 'plate'), ('read slide', 'memory sector'), ('lift fork arm pin', 'lift fork arm'), ('lift push rod pin', 'lift fork'), ('lift push rod pin', 'lift push rod'),
    ('line space rack pin', 'line space rack'), ('selector comb keeper', 'selector comb'),
    ('spring barrel', 'spring barrel lid'), ('spring barrel lid', 'mainspring'), ('spring barrel lid', 'barrel arbor'), ('memory sleeve', 'plate'), ('W follower', 'W follower axis'),
    ('W follower axis', 'W follower bracket'), ('W follower bracket', 'frame side'), ('W follower', 'plate'), ('W follower', 'escapement rod Y'),
    ('escapement rod Y', 'escapement bellcrank'), ('escapement bellcrank', 'escapement rod X'), ('escapement rod X', 'escapement stop'),
    ('guides', 'plate'), ('guides', 'tier carriage'), ('bail bracket', 'frame'),
    # rev. 0.8 selection unit: pins in sliders and slots, levers on node pins, bail on raised pins, fingers under pins
    # rev. 0.26: the levers have slots and no longer overlap anything: only the pins in what they are pressed into
    ('latch pin', 'bit slider'), ('bit pin', 'bit slider'), ('node pin', 'node slider'), ('input pin', 'node slider'), ('amplifier pin', 'output slider'),
    ('amplifier pin', 'tape clamp'), ('drive bail', 'latch pin'), ('fulcrum pin', 'fulcrum slide'), ('offset pivot', 'fulcrum bracket'),
    ('return rocker clip', 'return rocker pin'), ('read pulley clip', 'read pulley pin'), ('return lever spring rod', 'line space guide'), ('drive bellcrank clip', 'drive bellcrank axle'), ('rotate tape idler post', 'U-frame base'),
    ('rotate tape idler clip', 'rotate tape idler post'), ('fulcrum rod', 'fulcrum bracket'), ('lever clip', 'bit pin'), ('amplifier clip', 'amplifier pin'), ('offset clip', 'offset pivot'),
    ('drive bellcrank', 'drive bail'), ('drive bellcrank', 'drive link'), ('drive link', 'drive bail'), ('drive bellcrank', 'cam rod'),
    ('selector rod', 'latch pin'), ('lift bellcrank', 'lift output slider'), ('lift bellcrank', 'lift push rod'),
    ('lift bellcrank', 'lift bellcrank bracket'), ('lift bellcrank bracket', 'U-frame base'),
    ('guide plate', 'U-frame base'),

    ('frame ', 'frame '), ('beam', 'beam post'), ('beam', 'rail MGN12'), ('frame', 'beam post'), ('frame', 'carriage post'),
    ('carriage post', 'carriage rod'), ('rail MGN12', 'MGN12H block'), ('MGN12H block', 'U-frame base'),
    ('lever pivot rod', 'lever '), ('lever pivot rod', 'pivot bracket'), ('pivot bracket', 'frame cross'),
    ('lever keeper', 'pivot bracket'),      # rev. 0.16b: screwed down on the brackets
    ('stem ', 'cap '), ('lever ', 'key comb'), ('lever ', 'space comb'), ('stem ', 'lever '), ('plate ', 'lever '), ('grub ', 'plate '), ('grub ', 'bail '),
    ('shaft', 'bearing'), ('shaft', 'drum'), ('shaft', 'shuttle'), ('guide rod', 'drum'), ('guide rod', 'shuttle bushing'),
    ('shuttle bushing', 'shuttle'), ('type block', 'shuttle'), ('bearing', 'shaft tower'), ('bearing', 'U-frame base'),
    ('shaft tower', 'U-frame base'), ('stop rail', 'U-frame base'), ('stop rail', 'stop slider'), ('stop slider', 'stop finger'),
    ('pins block', 'U-frame base'), ('stop pin', 'pins block'), ('stop pin', 'U-frame base'), ('band pulley', 'pulley post'),
    ('pulley post', 'U-frame base'), ('band', 'drum'), ('band', 'band pulley'), ('band', 'stop finger'),
    ('lift fork bracket', 'U-frame base'),
    ('hammer axle', 'hammer'), ('hammer axle', 'U-frame arm'), ('U-frame arm', 'U-frame base'),
    ('carriage end plate', 'carriage bushing'), ('carriage bushing', 'carriage rod'), ('paper tube', 'carriage end plate'),
    ('feed roller', 'carriage end plate'), ('paper guide', 'carriage end plate'), ('carriage rack', 'carriage end plate'),
    ('paper', 'feed roller'), ('paper', 'paper guide'), ('paper', 'paper rest'), ('paper', 'pinch roller'),
    ('pinch roller', 'carriage end plate'), ('pinch roller shaft', 'pinch roller'), ('pinch roller shaft', 'carriage end plate'), ('pinch spring', 'pinch roller shaft'),
    ('pinch spring', 'carriage end plate'), ('paper rest', 'carriage end plate'),
    ('escapement shaft', 'escapement'), ('escapement wheel', 'carriage rack'), ('escapement bracket', 'frame back'),
    ('escapement dog', 'escapement wheel'), ('escapement stop', 'escapement wheel'),
    ('pusher ', 'lever '), ('push rod', 'pusher '), ('push rod', 'pusher comb'), ('pusher comb post', 'pusher comb'),
    ('pusher comb post', 'frame'), ('push rod', 'stop pin'), ('stop pin', 'stop finger'),
    ('sector shaft', 'sector '), ('sector bracket', 'frame'), ('sector shaft', 'sector bracket'), ('latch', 'sector bracket'),
    ('latch', 'sector '), ('bail bracket', 'frame'), ('ribbon post', 'beam'), ('ribbon spool', 'ribbon post'),
    ('ribbon guide', 'ribbon post'), ('ribbon', 'ribbon guide'), ('lift bail', 'lever '), ('key comb', 'stem '),
    ('space comb', 'stem '),
    ('column pusher', 'lever '), ('column pusher', 'pusher guide'), ('selector bar', 'column pusher'), ('selector bar', 'lever '),
    ('selector rod', 'selector bar'), ('selector rod', 'selector comb'), ('selector comb', 'selector post'), ('selector post', 'frame'),
    ('pusher guide', 'selector post'), ('latch pad', 'U-frame base'), ('latch pad', 'selector rod'), ('cam rod', 'whiffletree'), ('cam rod', 'latch pad'),
    ('cam rod', 'cam '), ('cam ', 'cycle shaft'), ('cycle stop arm', 'cycle shaft'), ('cycle stop arm pin', 'cycle stop arm'), ('cycle stop arm pin', 'cycle shaft'), ('memory lever M return spring', 'escapement bracket'), ('cycle stop arm', 'cycle stop latch'),
    ('cycle bearing block', 'cycle shaft'), ('cycle bearing block', 'frame'), ('tape rail', 'U-frame base'),
    ('tape rail', 'tape slider'), ('tape slider', 'tape clamp'), ('rotate tape', 'tape clamp'), ('rotate tape', 'pulley and detent'),
    ('whiffletree', 'U-frame base'), ('whiffletree', 'latch pad'), ('whiffletree', 'tape slider'), ('whiffletree', 'tape clamp'),
    ('detent pawl', 'U-frame base'), ('detent pawl', 'pulley and detent'), ('detent pawl', 'detent link'), ('detent link', 'cam rod'),
    ('hammer trip link', 'U-frame'), ('hammer trip link', 'cam rod'), ('pulley and detent', 'shaft'), ('pulley and detent', 'guide rod'),
    ('pulley and detent', 'bearing'),
    # rev. 0.21a: no gear pair here but the 2 : 1 bevels (0.08 mm3 of their drawing): teeth in mesh do not overlap, and the
    # governor's pinion, let through, turned with its gear instead of against it
    ('int1 shaft', 'int1 pinion'), ('int1 shaft', 'int1 gear'),
    ('int2 shaft', 'int2 pinion'), ('int2 shaft', 'bevel gear 24'), ('bevel gear 24', 'bevel pinion 12'), ('bevel pinion 12', 'lay shaft'),
    ('lay shaft', 'bevel lay'), ('bevel cycle', 'cycle shaft'), ('lay shaft', 'lay shaft bearing'),
    ('lay shaft bearing', 'frame'), ('motor cheek', 'shaft'), ('motor cheek', 'arbor'), ('motor cheek', 'frame'),
    ('spring barrel', 'mainspring'), ('spring barrel', 'barrel arbor'), ('mainspring', 'barrel arbor'), ('barrel arbor', 'motor plate'),
    ('barrel arbor', 'frame side'), ('barrel gear', 'barrel arbor'), ('barrel gear', 'pinion A'),
    ('arbor A', 'pinion A'), ('arbor A', 'gear A'), ('gear A', 'pinion B'), ('arbor B', 'pinion B'), ('arbor B', 'gear B'),
    ('gear B', 'pinion C'), ('pinion C', 'cycle shaft'), ('governor gear', 'cycle shaft'),
    ('governor pinion', 'governor arbor'), ('governor fan', 'governor arbor'), ('motor plate', 'frame'), ('arbor A', 'motor plate'),
    ('arbor B', 'motor plate'), ('cycle shaft', 'motor plate'), ('governor arbor', 'motor plate'), ('cycle stop latch', 'motor plate'),
    ('pinion A', 'gear A'), ('pinion B', 'gear B'), ('cycle shaft', 'frame side'),
]


EXTRA = {}        # rev. 0.16b: a fastener -> the parts it sits in (fasteners.apply, filled before any check)


@functools.lru_cache(maxsize=None)          # rev. 0.16a: a pure function of the two names, asked again in every state
def allowed(a, b):
    if b in EXTRA.get(a, ()) or a in EXTRA.get(b, ()):
        return True
    if a.startswith('bail ') and b.startswith('bail ') and a.split()[1] == b.split()[1]:
        return True          # bar and side of the same frame
    for x, y in ALLOW:
        if (x in a and y in b) or (x in b and y in a):
            return True
    return False


try:                                   # rev. 0.17a: each housing and its stops' hosts
    import sheaths as _SH
    ALLOW += [(f'sheath {n_}', h_) for n_, hs_ in _SH.all_hosts().items() for h_ in hs_]
    # rev. 0.25: the cords inside go on through the stops and what holds them (bores.py cuts the holes)
    ALLOW += [('wire cord in', h_) for h_ in ('escapement bracket', 'esc follower bracket', 'carriage release bracket', 'W latch wire post', 'W wire bracket',
                                              'margin lock wire post', 'margin lock block', 'O wire clip', 'H cable end', 'shift cable end', 'H bracket',
                                              'N wire housing block', 'sheath stop', 'wire cord', 'wire end', 'wire anchor', 'read cord', 'read slide cord', 'H slide cord')]
    # the reading channels' housings go down as a bundle along the head's post: they lie on it and on each other
    ALLOW += [('sheath read', 'sheath read'), ('sheath read', 'reading post'), ('sheath read', 'reading arm pin'), ('sheath read', 'reading arm dowel')]
except ImportError:
    pass


_BB = RC.IdMemo()


def bboxes(parts):
    """rev. 0.18d: a mesh's box is kept by the mesh object (the same mesh in many states: 0.45 ms a call was 0.9 s a
    state)"""
    return np.array([_BB.get(p.mesh, lambda m: np.array(m.bounding_box(), float)) for p in parts])


def interferences(parts, tol=0.05, skip_allowed=True):
    bb = bboxes(parts)
    res = []
    n = len(parts)
    for i in range(n):
        lo, hi = bb[i, :3], bb[i, 3:]
        ov = np.all(bb[i + 1:, :3] < hi - tol, 1) & np.all(bb[i + 1:, 3:] > lo + tol, 1)
        for j in np.nonzero(ov)[0] + i + 1:
            a, b = parts[i], parts[j]
            if skip_allowed and allowed(a.name, b.name):
                continue
            v = RC.pair_volume(a.mesh, b.mesh)     # rev. 0.18d: kept by the meshes' keys
            if v > tol:
                res.append((a.name, b.name, v))
    return res


def bed_fit(m, bed=(220.0, 220.0, 250.0), keep_up=False):
    """Lay a part on the bed: lowest height that fits, rotations about Z in 1 deg steps.
    keep_up: the part is already oriented for printing (only rotations about Z)."""
    best = None
    ors = [(0, 0)] if keep_up else [(0, 0), (90, 0), (0, 90), (180, 0), (-90, 0), (0, -90)]
    for rx, ry in ors:
        mm = m.rotate((rx, ry, 0))
        V = np.asarray(mm.to_mesh().vert_properties)[:, :3]
        h = V[:, 2].max() - V[:, 2].min()
        for a in range(0, 90, 1):
            c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
            x = V[:, 0] * c - V[:, 1] * s; y = V[:, 0] * s + V[:, 1] * c
            w, d = x.max() - x.min(), y.max() - y.min()
            fits = w <= bed[0] and d <= bed[1] and h <= bed[2]
            key = (not fits, round(h, 1), max(w, d))
            if best is None or key < best[0]:
                best = (key, (rx, ry, a), (w, d, h), fits)
    return best[1], best[2], best[3]
