# ServoProject source inputs

Author: Adam Bäckström. Original project:
https://github.com/adamb314/ServoProject

Revision: `7a80c914be54e71f6d608ed3854188e269883d7c`.
License: Creative Commons Attribution 3.0 United States; the original
`LICENSE.txt` is included. `manifest.json` records every original input and
its SHA-256 after LF normalization. `vendor_source.py` verifies these hashes.
No controller or communication method bodies in this directory are changed.

The adjacent research build scripts produce a separate, inspectable overlay.
That overlay changes storage to Flash views/static lifetime, replaces Arduino
hardware/thread interfaces, extracts CurrentControlModel and DCServo handler
methods from mixed files, and substitutes a one-node fixed slot for the
parser's vector. The buffered half-duplex wrapper validates complete requests
before the original parser and buffers replies until parsing is complete.
These are STS research adaptations, not modifications to this pinned copy.

This checkpoint is NONFLASHABLE and does not fit the current application
budget. It has not been installed or physically qualified.
