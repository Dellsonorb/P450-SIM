"""Strict log-contract adapter for the immutable Ground orchestrator."""


_PHYSICAL_ATTACHMENT_TOKENS = (
    "[VERIFY_GRASP] contact-qualified brick attachment",
    "preopened=1",
    "left_contact=1",
    "right_contact=1",
    "brick_bracketed=1",
    "opposed_normals=1",
)


def normalize_pick_log_message(message):
    """Expose new guarded-contact wording to the frozen status parser.

    Ground e3db0f9 recognizes the word ``attached`` while the newer physical
    guarded service reports ``attachment``.  Promotion is allowed only when
    the complete physical pre-open/contact/bracketing evidence is present.
    """
    text = str(message)
    complete = (
        "[ERROR]" not in text and
        "attached=1" not in text and
        all(token in text for token in _PHYSICAL_ATTACHMENT_TOKENS)
    )
    if not complete:
        return text, {
            "normalized": False,
            "reason": "PASSTHROUGH",
        }
    return text + " attached=1", {
        "normalized": True,
        "reason": "CONTACT_QUALIFIED_ATTACHMENT",
        "required_evidence": list(_PHYSICAL_ATTACHMENT_TOKENS[1:]),
    }
