#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Moves the Perforce server's persistent EBS data volumes to a new EC2 instance launched from a newer AMI, and then
# reinstalls and restarts the Perforce server on the new instance. This script only handles instances whose ~/.spconfig
# declares SERVER_TYPE "perforce" (see spear.server.get_remote_spconfig(...)). Run
# run_server_perforce_pre_update.py first, because this script reads the files that it saves to
# --local-output-dir/<aws-instance-name> (including the update ID, perforce.json, and the perforce dir), and it doesn't
# recompute them. These files also include its other args (e.g., --aws-ami-id, --aws-region, --ssh-key,
# --p4-admin-user, and --p4-bin), so you only need to specify --aws-instance-name (and --local-output-dir, if you
# specified it for run_server_perforce_pre_update.py).
#
# We run the same steps as run_server_default_update.py, along with the following Perforce-specific steps:
#
#     1.  Before the old instance is stopped, we stop its Perforce server with p4dctl, so the snapshots and the moved
#         data volumes are consistent.
#     2.  After the data volumes, /etc/fstab, the firewall rules, and ~/.spconfig have been restored on the new
#         instance, we install the Perforce package signing key, restore /etc/apt/sources.list.d/perforce.list, and
#         install the newest build of the old p4d's release (e.g., 2026.1) from Perforce's apt repo, because the repo
#         doesn't keep older builds. We require that the new perforce user has the same UID and GID as the old one,
#         because the files on the data volumes are owned by them.
#     3.  Restore the remaining saved Perforce config files (e.g., /etc/perforce/p4dctl.conf), along with the mode and
#         owner of each saved file and dir, and check the Perforce files on the data volumes.
#     4.  Upgrade the Perforce database (p4d -xu), which doesn't change anything if it is already up to date, start
#         the Perforce server with p4dctl, and check that it is running, from the new instance and from this machine.
#         From this machine, we log in as --p4-admin-user and log the Perforce server's config, users, and depots (see
#         spear.server.check_local_perforce_connection(...)). Run p4d-maintenance.sh once, so we find out right away
#         if the nightly maintenance doesn't work.
#
# We do all of the Perforce-specific steps before renaming the new instance to <aws-instance-name>, so the update isn't
# marked as finished until the Perforce server is running on the new instance.
#
# Like run_server_default_update.py, it is safe to fix the problem and run this script again with the same arguments if
# it fails or is interrupted, and it continues where it left off. If the Perforce server's P4PORT on this machine
# depends on the old instance's public IP address (i.e., if --p4-port wasn't specified when running
# run_server_perforce_pre_update.py and the old instance doesn't have an elastic IP), then the new P4PORT uses
# the new instance's public IP address.
#
# Requires the system ssh client and the p4 client. See run_server_default_pre_update.py for how AWS credentials
# are read, and run_server_perforce_pre_update.py for how the Perforce password is read.
#
# Example:
#
#     python run_server_perforce_update.py \
#         --aws-instance-name my-aws-instance
#

import argparse
import os
import posixpath
import shlex
import spear
import subprocess


parser = argparse.ArgumentParser()
parser.add_argument("--aws-instance-name", required=True) # value of the old instance's Name tag before the update
parser.add_argument("--pin-p4-version", action="store_true") # hold the Perforce packages, so apt-get upgrade doesn't upgrade them
parser.add_argument("--local-output-dir", default=spear.path.realpath(os.path.dirname(__file__), "tmp", "run_server")) # same as for run_server_perforce_pre_update.py
args = parser.parse_args()

server_type = "perforce"

perforce_list_file = "/etc/apt/sources.list.d/perforce.list"


#
# Remote (via SSH to the instance). Every remote command assumes that the instance runs Linux.
#

# We can only connect to the old instance while it is running, and once it is stopped, its Perforce server isn't
# running either.
def stop_remote_old_perforce_server(old_instance, perforce):
    spear.log("Stopping Perforce server on old instance...")

    p4d_server = perforce["p4d_server"]
    state = old_instance["State"]["Name"]
    if state == "running":
        args.ssh_host = old_instance["PublicIpAddress"]
        if spear.server.is_remote_perforce_server_running(args=args, p4d_server=p4d_server):
            spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n p4dctl stop {shlex.quote(p4d_server['name'])}")
            assert not spear.server.is_remote_perforce_server_running(args=args, p4d_server=p4d_server)
        else:
            spear.log("The Perforce server on the old instance isn't running.")
    else:
        assert state in ["stopping", "stopped"]
        spear.log(f"The old instance is {state}, so its Perforce server isn't running.")

    spear.log("Finished stopping Perforce server on old instance.")

def update_remote_new_perforce_server(perforce, remote_volumes):
    spear.log("Updating Perforce server on new instance via SSH...")

    p4d_server = perforce["p4d_server"]

    # perforce.list must be restored before installing the package, because it tells apt where to find the package,
    # and we restore the other files afterwards, so the package doesn't overwrite them.
    spear.server.install_remote_perforce_keyring(args=args)
    spear.server.update_remote_perforce_files(args=args, files={ path: backup_file for path, backup_file in perforce["backup_files"].items() if path == perforce_list_file })
    p4_release, _ = spear.server.get_p4d_release_and_build(p4d_version=perforce["p4d_version"])
    spear.server.install_remote_perforce_packages(args=args, p4_release=p4_release, hold=args.pin_p4_version)
    _check_remote_perforce_user(perforce=perforce)
    spear.server.update_remote_perforce_files(args=args, files={ path: backup_file for path, backup_file in perforce["backup_files"].items() if path != perforce_list_file })
    spear.server.update_remote_perforce_dirs(args=args, dirs=perforce["dirs"])

    perforce_dirs = spear.server.check_remote_perforce_dirs(args=args, p4d_server=p4d_server, data_mount_points=remote_volumes["data_mount_points"])
    assert perforce_dirs == perforce["dirs"]

    spear.server.start_remote_perforce_server(args=args, p4d_server=p4d_server)
    p4d_version = spear.server.check_remote_new_perforce_server(args=args, p4d_server=p4d_server)

    # We don't want to silently downgrade the Perforce server.
    old_p4d_release_and_build = spear.server.get_p4d_release_and_build(p4d_version=perforce["p4d_version"])
    new_p4d_release_and_build = spear.server.get_p4d_release_and_build(p4d_version=p4d_version)
    assert new_p4d_release_and_build[0] == old_p4d_release_and_build[0]
    assert new_p4d_release_and_build[1] >= old_p4d_release_and_build[1]

    spear.server.run_remote_perforce_maintenance(args=args, p4d_server=p4d_server)

    spear.log("Finished updating Perforce server on new instance via SSH.")

    return p4d_version


#
# Common
#

def log_new_perforce_server(perforce, p4d_version, p4_port):
    spear.log("New Perforce server:")
    spear.server.log_dict(d={
        "Name": perforce["p4d_server"]["name"],
        "P4PORT": p4_port,
        "Oldp4dVersion": perforce["p4d_version"],
        "Newp4dVersion": p4d_version})


#
# Private remote
#

# The p4-server package creates the perforce user. If this fails, the new perforce user's UID or GID differs from the
# old one, so the files on the data volumes aren't owned by the new perforce user. Change the new perforce user's UID
# and GID to the saved ones (see perforce.json), and run this script again.
def _check_remote_perforce_user(perforce):
    spear.log("Checking perforce user...")

    user_uid = spear.server.run_remote_cmd(args=args, remote_cmd="id -u perforce", stdout=subprocess.PIPE, text=True).stdout.strip()
    user_gid = spear.server.run_remote_cmd(args=args, remote_cmd="id -g perforce", stdout=subprocess.PIPE, text=True).stdout.strip()
    spear.log(f"perforce user UID/GID: {user_uid}/{user_gid}")
    spear.log(f"Saved perforce user UID/GID: {perforce['perforce_uid']}/{perforce['perforce_gid']}")
    assert [user_uid, user_gid] == [str(perforce["perforce_uid"]), str(perforce["perforce_gid"])]

    db_user_file = posixpath.join(perforce["p4d_server"]["root"], "db.user")
    file_uid_gid = spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n stat -c '%u %g' {shlex.quote(db_user_file)}", stdout=subprocess.PIPE, text=True).stdout.split()
    spear.log(f"{db_user_file} UID/GID: {file_uid_gid[0]}/{file_uid_gid[1]}")
    assert file_uid_gid == [user_uid, user_gid]

    spear.log("Finished checking perforce user.")

if __name__ == "__main__":

    # local

    saved = spear.server.read_local_output_files(args=args, server_type=server_type)
    perforce = spear.server.read_local_perforce_output_files(args=args)
    spear.server.check_local_ssh(args=args)
    p4_bin = spear.server.check_local_p4(args=args)
    p4_password = spear.server.get_local_p4_password(args=args)
    p4_env = spear.server.get_local_p4_env()

    # aws

    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    spear.server.check_aws_caller_identity(aws_session=aws_session)
    old_instance = spear.server.get_aws_old_instance(aws_session=aws_session, saved=saved)
    new_instance = spear.server.get_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)

    if new_instance is not None and spear.server.get_aws_tag(resource=new_instance, key="Name") == args.aws_instance_name:

        spear.log(
            f"The new instance {new_instance['InstanceId']} is already named '{args.aws_instance_name}', so this update is already finished, ",
            "and there is nothing to do. To start another update, run run_server_perforce_pre_update.py again.")

    else:

        spear.server.check_aws_old_instance(args=args, saved=saved, old_instance=old_instance)
        stop_remote_old_perforce_server(old_instance=old_instance, perforce=perforce)
        spear.server.retire_aws_old_instances(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)
        new_instance = spear.server.update_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        new_instance = spear.server.move_aws_data_volumes(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        args.ssh_host = new_instance["PublicIpAddress"]
        remote_volumes = spear.server.update_remote_new_instance(args=args, saved=saved, new_instance=new_instance, server_type=server_type)
        p4d_version = update_remote_new_perforce_server(perforce=perforce, remote_volumes=remote_volumes)
        p4_port = spear.server.get_local_p4_port(args=args, p4d_server=perforce["p4d_server"], public_ip_address=new_instance["PublicIpAddress"])
        spear.server.trust_local_perforce_server(p4_bin=p4_bin, p4_port=p4_port)
        spear.server.check_local_perforce_connection(args=args, p4_bin=p4_bin, p4_env=p4_env, p4_port=p4_port, p4_password=p4_password)
        spear.server.finish_aws_server_update(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        spear.server.log_aws_new_instance(args=args, aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"], remote_volumes=remote_volumes)

        log_new_perforce_server(perforce=perforce, p4d_version=p4d_version, p4_port=p4_port)
        old_instance_name = spear.server.get_aws_old_instance_name(aws_instance_name=args.aws_instance_name)
        snapshot_description = spear.server.get_aws_snapshot_description(args=args, old_instance_id=old_instance["InstanceId"], update_id=saved["update_id"])
        spear.log(
            f"The old instance {old_instance['InstanceId']} is now named '{old_instance_name}'. ",
            "It is stopped, and it will be terminated (along with its remaining volumes) by the next update. ",
            f"The snapshots with the description '{snapshot_description}' will also be deleted by the next update. ",
            "To start the next update, run run_server_perforce_pre_update.py again.")

    spear.log("Done.")
