/*
 * This file and its contents are supplied under the terms of the
 * Common Development and Distribution License ("CDDL"), version 1.0.
 * You may only use this file in accordance with the terms of version
 * 1.0 of the CDDL.
 *
 * A full copy of the text of the CDDL should have accompanied this
 * source.  A copy of the CDDL is also available via the Internet at
 * http://www.illumos.org/license/CDDL.
 */

/*
 * Declarations of the client stubs (gssd_clnt_stubs.c) and helpers
 * (gssd_release_name_and_type.c) that gssdtest calls, so that LP64 callers
 * don't assume an int return value.  Generated from the function definitions
 * with gcc -aux-info.  K&R definitions get declarations without a parameter
 * list, which keeps their old argument promotions; prototyped definitions
 * keep their prototypes.
 */

#ifndef _GSSDTEST_PROTO_H
#define	_GSSDTEST_PROTO_H

extern OM_uint32 gss_release_oid_set_and_oids();
extern OM_uint32 gssd_release_name_and_type();
extern OM_uint32 kgss_accept_sec_context(OM_uint32 *minor_status, gss_ctx_id_t *context_handle, gss_cred_id_t verifier_cred_handle, gss_buffer_t input_token, gss_channel_bindings_t input_chan_bindings, gss_buffer_t src_name, gss_OID *mech_type, gss_buffer_t output_token, int *ret_flags, OM_uint32 *time_rec, gss_cred_id_t *delegated_cred_handle, uid_t uid);
extern OM_uint32 kgss_accept_sec_context_wrapped();
extern OM_uint32 kgss_acquire_cred();
extern OM_uint32 kgss_acquire_cred_wrapped();
extern OM_uint32 kgss_add_cred();
extern OM_uint32 kgss_add_cred_wrapped();
extern OM_uint32 kgss_context_time();
extern OM_uint32 kgss_delete_sec_context(OM_uint32 *minor_status, gss_ctx_id_t *context_handle, gss_buffer_t output_token);
extern OM_uint32 kgss_delete_sec_context_wrapped();
extern OM_uint32 kgss_display_status();
extern OM_uint32 kgss_export_sec_context();
extern OM_uint32 kgss_export_sec_context_wrapped();
extern OM_uint32 kgss_get_group_info();
extern OM_uint32 kgss_import_sec_context();
extern OM_uint32 kgss_import_sec_context_wrapped();
extern OM_uint32 kgss_indicate_mechs();
extern OM_uint32 kgss_init_sec_context(OM_uint32 *minor_status, gss_cred_id_t claimant_cred_handle, gss_ctx_id_t *context_handle, gss_name_t target_name, gss_OID mech_type, int req_flags, OM_uint32 time_req, gss_channel_bindings_t input_chan_bindings, gss_buffer_t input_token, gss_OID *actual_mech_type, gss_buffer_t output_token, int *ret_flags, OM_uint32 *time_rec, uid_t uid);
extern OM_uint32 kgss_init_sec_context_wrapped();
extern OM_uint32 kgss_inquire_cred();
extern OM_uint32 kgss_inquire_cred_by_mech();
extern OM_uint32 kgss_inquire_cred_by_mech_wrapped();
extern OM_uint32 kgss_inquire_cred_wrapped();
extern OM_uint32 kgss_process_context_token();
extern OM_uint32 kgss_release_cred();
extern OM_uint32 kgss_release_cred_wrapped();
extern OM_uint32 kgss_seal(OM_uint32 *minor_status, gss_ctx_id_t context_handle, int conf_req_flag, int qop_req, gss_buffer_t input_message_buffer, int *conf_state, gss_buffer_t output_message_buffer);
extern OM_uint32 kgss_seal_wrapped();
extern OM_uint32 kgss_sign(OM_uint32 *minor_status, gss_ctx_id_t context_handle, int qop_req, gss_buffer_t message_buffer, gss_buffer_t msg_token);
extern OM_uint32 kgss_sign_wrapped();
extern OM_uint32 kgss_unseal(OM_uint32 *minor_status, gss_ctx_id_t context_handle, gss_buffer_t input_message_buffer, gss_buffer_t output_message_buffer, int *conf_state, int *qop_state);
extern OM_uint32 kgss_unseal_wrapped();
extern OM_uint32 kgss_verify(OM_uint32 *minor_status, gss_ctx_id_t context_handle, gss_buffer_t message_buffer, gss_buffer_t token_buffer, int *qop_state);
extern OM_uint32 kgss_verify_wrapped();
extern OM_uint32 kgsscred_expname_to_unix_cred();
extern OM_uint32 kgsscred_name_to_unix_cred();

#endif	/* _GSSDTEST_PROTO_H */
