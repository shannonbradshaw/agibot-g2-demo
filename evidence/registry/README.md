# Registry: versions 0.1.0 to 0.1.6 deprecated, 2026-12-07

Shannon, 2026-12-07, asked whether to remove or leave registry versions 0.1.0 to 0.1.6 of `shannon:agibot-g2-demo`: "remove". The registry API has no call that deletes one version of a module; it has `DeprecateRegistryItemVersion`. So the seven versions are deprecated, with the message "Superseded by 0.1.7; see shannonbradshaw/agibot-g2-demo". Version 0.1.7 and the module itself are not deprecated. The module is still private.

## What was done

`scripts/deprecate_versions.py apply`, once, at 18:16:01Z, with the Viam Python SDK 0.80.0 (`AppClient.deprecate_registry_item_version`). The script first checks that the module has exactly versions 0.1.0 to 0.1.7 and stops otherwise.

- `sdk-before-and-after.txt`: every version's deprecation state read from the registry before and after. After: 0.1.0 to 0.1.6 deprecated at 18:16:01Z with the message, 0.1.7 not deprecated, the module not deprecated.
- `cli-module-versions.txt`: `viam module versions --id shannon:agibot-g2-demo` afterward, CLI 1.2.0. This CLI version prints each version and platform and no deprecation flag, so the SDK read is the record.

## What deprecating a version does

Read in `viamrobotics/app` at `58684486f6` (private; paths only):

- `domains/service/registry_item.go:929-990`: the handler checks write permission on the owning organization and that the version exists, then stores a `deprecated_status` (time and message) on that version. `UndeprecateRegistryItemVersion` clears it.
- `data/registry_item.go:681-682`: the field on a module version.
- The only non-test Go code that reads a version's `deprecated_status` is the conversion to the API reply (`data/registry_item_proto.go:142, 521`). The code that resolves a machine's version specification does not read it: `data/module.go:274-320` turns `latest`, `latest-with-prerelease` and pins into semver constraints, and `ModuleMetadata.LatestVersion` (`data/registry_item.go:441-459`) skips only versions marked deleted and reload versions.

So a deprecated version is flagged for people and tools that read the registry, and it can still be resolved and downloaded. I read the Go backend only: I did not read the web UI, and I did not trace what sets a version's `deleted` mark.

## The machine

`g2-sandbox` pins the module to exactly `0.1.7`, which is not deprecated, so nothing about it changes. Checked after the change: the part's config still says `0.1.7`; read 35 seconds after the change, the machine's log had no line newer than 18:15:05Z, which is before the change, and no error among its last 61 lines; and the service answered `status` from the same module process (the run id of the 17:56Z home).
