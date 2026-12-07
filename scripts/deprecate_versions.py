"""Deprecate versions 0.1.0 to 0.1.6 of shannon:agibot-g2-demo. Only those seven, only that module.

Without arguments it lists the versions and changes nothing; with "apply" it deprecates.
Environment: VIAM_API_KEY, VIAM_API_KEY_ID (an owner key of the organization). Run once, 2026-12-07.
"""
import asyncio, datetime, json, os, sys
from viam.rpc.dial import DialOptions
from viam.app.viam_client import ViamClient

ITEM = "shannon:agibot-g2-demo"
VERSIONS = ["0.1.0", "0.1.1", "0.1.2", "0.1.3", "0.1.4", "0.1.5", "0.1.6"]
MESSAGE = "Superseded by 0.1.7; see shannonbradshaw/agibot-g2-demo"

def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")

async def show(app, label):
    item = await app.get_registry_item(ITEM)
    print(f"{label} ({now()}): {item.item_id}, visibility {item.visibility}, item deprecated: {item.HasField('deprecated_status')}")
    for v in item.module_metadata.versions:
        dep = v.deprecated_status if v.HasField("deprecated_status") else None
        print(f"  {v.version}: " + (f"deprecated at {dep.deprecated_at.ToDatetime().isoformat(timespec='seconds')}Z, message {dep.message!r}" if dep else "not deprecated"))
    return item

async def main():
    opts = DialOptions.with_api_key(os.environ["VIAM_API_KEY"], os.environ["VIAM_API_KEY_ID"])
    client = await ViamClient.create_from_dial_options(opts)
    try:
        app = client.app_client
        item = await show(app, "before")
        have = [v.version for v in item.module_metadata.versions]
        assert sorted(have) == sorted(VERSIONS + ["0.1.7"]), have
        if sys.argv[1:] == ["apply"]:
            for version in VERSIONS:
                await app.deprecate_registry_item_version(ITEM, version, MESSAGE)
                print(f"deprecated {version} ({now()})")
            await show(app, "after")
    finally:
        client.close()

asyncio.run(main())
