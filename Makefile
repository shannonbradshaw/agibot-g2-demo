# One command runs every test: make test. No network, hardware or paid resource.
.PHONY: test lint build module

test:
	go vet ./...
	go test -race -count=1 ./...

lint:
	sh scripts/check_gofmt.sh

# The sandbox runs linux/amd64. The binary is static, so it needs nothing installed.
build:
	CGO_ENABLED=0 GOOS=linux GOARCH=amd64 go build -tags no_cgo -ldflags="-s -w" -o bin/agibot-g2-demo ./cmd/module

module: build
	tar czf module.tar.gz meta.json bin/agibot-g2-demo LICENSE NOTICE.md LICENSES
