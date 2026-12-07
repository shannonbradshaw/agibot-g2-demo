package motiondemo

import (
	"fmt"

	"go.viam.com/rdk/spatialmath"
)

func sprintf(format string, args ...interface{}) string { return fmt.Sprintf(format, args...) }

func r3AA() spatialmath.R4AA { return spatialmath.R4AA{Theta: 0, RX: 0, RY: 0, RZ: 1} }
