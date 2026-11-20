#!/usr/bin/env python3
"""ethz-asl/opengv needs catkin_simple (not installed): use plain catkin, build only the library."""
import re
import sys

d = sys.argv[1]
c = open(d + '/CMakeLists.txt').read()
c = c.replace('find_package(catkin_simple REQUIRED)\n    catkin_simple()',
              'find_package(catkin REQUIRED)\n    catkin_package(INCLUDE_DIRS include LIBRARIES opengv)')
c = c.replace('cs_add_library(${PROJECT_NAME} SHARED', 'add_library(${PROJECT_NAME} SHARED')
# test programs of the catkin branch are not needed (saves build time)
c = re.sub(r'\n      cs_add_library\(random_generators.*?(?=\n      cs_install\(\))', '', c, flags=re.S)
c = re.sub(r'\n *cs_(install|export)\(\)', '', c)
assert 'cs_' not in c and 'catkin_simple' not in c
open(d + '/CMakeLists.txt', 'w').write(c)
p = open(d + '/package.xml').read().replace('  <buildtool_depend>catkin_simple</buildtool_depend>\n', '')
open(d + '/package.xml', 'w').write(p)
# Sturm root polishing: with NaN coefficients (degenerate 5-point sample) the Newton loop never ends
s = open(d + '/src/math/Sturm.cpp').read()
cap = 'for( int newtonIt = 0; !converged && newtonIt < 100; newtonIt++ )  // LAB6: iteration cap'
if cap not in s:
    assert s.count('while( !converged )') == 1
    s = s.replace('while( !converged )', cap)
open(d + '/src/math/Sturm.cpp', 'w').write(s)
print('patched', d)
