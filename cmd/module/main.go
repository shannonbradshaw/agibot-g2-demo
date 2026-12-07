// The module serves shannon:agibot-g2-demo:motion-demo, a generic service.
package main

import (
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/generic"

	"github.com/shannonbradshaw/agibot-g2-demo/motiondemo"
)

func main() {
	module.ModularMain(resource.APIModel{API: generic.API, Model: motiondemo.Model})
}
